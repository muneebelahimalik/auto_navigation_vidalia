#!/usr/bin/env python3
"""
row_navigator.py — Autonomous centre-row navigation state machine.

Ties together live LiDAR perception, obstacle safety, and pure-pursuit
control into a self-contained autonomy loop that needs NO pre-built map:

    ACQUIRE  -> lock onto the centre crop row while stationary
    FOLLOW   -> pure-pursuit drive along the row
    ROW_END  -> crop ahead has run out at the headland
    HEADLAND -> open-loop turn onto the next bed (optional, gated)
    OBSTACLE_WAIT -> something is in the path or a wheel track; hold

Safety overrides everything: any occupied zone forces OBSTACLE_WAIT and a
zero velocity command immediately.

Motion is gated by ``auto``.  In perception-only mode the full state
machine still runs and the command it *would* send is shown on the status
line, but no velocity is ever written to the canbus — the recommended way
to validate detection before letting the robot move.
"""

from __future__ import annotations

import asyncio
import json
import math
import os
import struct
import threading
import time
from typing import Optional

import numpy as np

from canbus.canbus_interface import CanbusInterface
from lidar.lidar_driver import LidarDriver
from lidar.obstacle_filter import tilt_correct_pts, yaw_correct_pts
from navigation.headland import HeadlandTurn
from navigation.state_logic import (
    follow_loss_is_row_end, follow_loss_action, approach_action,
    acquire_rowend_escape, rowend_count_update, post_turn_loss_action,
    turn_reacquired, headland_exit_row_continues, search_creep_reached_end,
    rate_limit_linear,
)
from navigation.row_controller import PurePursuitController
from navigation.row_perception import RowDetector, RowEstimate
from navigation.row_safety import SafetyMonitor
from navigation.scan_accumulator import ScanAccumulator

# Optional enhanced modules — imported lazily to keep baseline import-clean.
try:
    from camera.depth_to_points import DepthToPoints as _DepthToPoints
except ImportError:
    _DepthToPoints = None  # type: ignore

try:
    from navigation.ekf_estimator import RowEKF as _RowEKF
except ImportError:
    _RowEKF = None  # type: ignore

try:
    from navigation.odometry import WheelOdometry as _WheelOdometry
except ImportError:
    _WheelOdometry = None  # type: ignore


def _write_shm_bgr(img: np.ndarray, path: str) -> None:
    """Write BGR numpy HxWx3 uint8 image to shm as: int32 H, int32 W, raw bytes."""
    try:
        h, w = img.shape[:2]
        raw = struct.pack("<ii", h, w) + img.astype(np.uint8).tobytes()
        tmp = path + ".tmp"
        with open(tmp, "wb") as f:
            f.write(raw)
        os.rename(tmp, path)
    except OSError:
        pass


class _S:
    ACQUIRE = "ACQUIRE"
    FOLLOW = "FOLLOW"
    ROW_END = "ROW_END"
    OBSTACLE_WAIT = "OBSTACLE_WAIT"
    HEADLAND = "HEADLAND"
    APPROACH = "APPROACH"      # post-turn: drive into the next row until it locks
    DONE = "DONE"


# States that make up the headland manoeuvre — paused (not aborted) when the
# safety monitor trips, and resumed in place.  APPROACH is the final leg that
# drives the robot forward into the next row until perception re-acquires it.
_HEADLAND_STATES = (_S.HEADLAND, _S.APPROACH)


def _forward_coverage(pts: np.ndarray) -> float:
    """Share of the forward ±60° (5° slices) that has LiDAR returns — 1.0 for a
    whole scan, ~0.5 when packet loss took a whole side (field 2026-11-06).
    Every 4th point is enough and keeps this ~1 ms."""
    if pts is None or len(pts) == 0:
        return 0.0
    p = pts[::4]
    az = np.degrees(np.arctan2(p[:, 0], p[:, 1]))
    az = az[np.abs(az) < 60.0]
    if len(az) == 0:
        return 0.0
    occ = np.bincount(((az + 60.0) // 5.0).astype(int), minlength=24)[:24] > 0
    return float(occ.mean())


class RowNavigator:
    """Autonomous crop-row follower driven by a stream of VLP-16 scans."""

    def __init__(
        self,
        canbus: Optional[CanbusInterface],
        detector: RowDetector,
        safety: SafetyMonitor,
        controller: PurePursuitController,
        *,
        auto: bool = False,
        rows: int = 1,
        headland: bool = False,
        slam=None,
        self_radius: float = 1.5,
        acquire_conf: float = 0.35,
        acquire_frames: int = 5,
        row_end_conf: float = 0.70,
        row_end_frames: int = 15,
        row_end_min_dist: float = 1.5,
        obstacle_clear_secs: float = 1.5,
        row_end_green: float = 0.04,
        row_spacing: float = 0.76,
        headland_exit_dist: float = 1.0,
        first_turn_sign: float = 1.0,
        headland_speed: float = 0.15,
        headland_turn_rate: float = 0.30,
        headland_radius: float = 0.0,
        headland_arc_cap: float = 3.0,
        turn_scrub_comp: float = 0.5,
        reacquire_conf: float = 0.72,
        reacquire_align_deg: float = 11.5,
        reacquire_offset: float = 0.40,
        reacquire_frames: int = 4,
        # With a live IMU (rot=…[imu]) these are TRUE degrees, so a U-turn must
        # come most of the way around before perception is allowed to end it —
        # otherwise it locks a row while still ~30° short and the robot drives
        # into the rows at an angle.  (The old 150/175 were tuned for the wheel
        # regime, where 150° displayed ≈ 110° physical.)
        reacquire_min_turn_deg: float = 170.0,
        turn_complete_deg: float = 178.0,
        reacquire_min_arc: float = 4.0,
        approach_speed: float = 0.12,
        approach_max_dist: float = 3.0,
        approach_acquire_frames: int = 3,
        post_turn_max_dist: float = 5.0,
        row_end_search_dist: float = 2.0,
        accumulate_scans: int = 1,
        capture_intensity: bool = False,
        heading_source=None,
        align_heading: bool = False,
        align_thresh: float = 0.14,
        align_rate: float = 0.20,
        max_align_frames: int = 20,
        left_cam=None,
        right_cam=None,
        vis_detector=None,
        depth_left=None,
        depth_right=None,
        depth_pts_left=None,
        depth_pts_right=None,
        ekf=None,
        odometry=None,
        tilt_rad: float = 0.0,
        yaw_rad: float = 0.0,
        cam_block_frames: int = 3,
        cam_self_radius: float = 2.0,
        ros2_bridge: bool = False,
        follow_miss_thresh: int = 4,
        acq_miss_thresh: int = 2,
        scan_timeout: float = 0.5,
        cam_stale_secs: float = 1.5,
        cam_fusion: str = "estimate",
        telemetry=None,
        accel_limit: float = 0.0,
        decel_limit: float = 0.0,
    ) -> None:
        self.canbus = canbus
        # Forward-speed rate limits (m/s², 0 = off) while driving down a row
        # (FOLLOW / APPROACH) — see ``state_logic.rate_limit_linear``.
        self.accel_limit = accel_limit
        self.decel_limit = decel_limit
        self.detector = detector
        # Motion-compensated multi-scan accumulation for the ROW FIT only (dense
        # canopy signal restoration).  n=1 → pass-through (no change).  Fed the
        # corrected robot-frame cloud; the raw single scan still drives the
        # safety monitor / bridge / capture (see the loop).
        self.accumulator = ScanAccumulator(accumulate_scans)
        self.accumulate_scans = accumulate_scans
        # Capture per-return intensity (Nx4 from the driver) — split off as a
        # PARALLEL column and saved with the recorded scans; the live geometry
        # arrays (detector / safety / bridge / accumulator) stay Nx3, so this is
        # a zero-risk addition to the hot path.  For offline residue-strip
        # discriminator development on real intensity data (see replay_scans.py).
        self.capture_intensity = capture_intensity
        self.safety = safety
        self.controller = controller
        self.auto = auto
        self.rows = max(1, rows)
        self.headland = headland
        self.slam = slam
        self.self_radius = self_radius
        self.cam_self_radius = cam_self_radius
        self.left_cam = left_cam
        self.right_cam = right_cam
        self.vis_detector = vis_detector
        self.depth_left = depth_left
        self.depth_right = depth_right
        self.depth_pts_left = depth_pts_left
        self.depth_pts_right = depth_pts_right
        self.ekf = ekf
        self.odometry = odometry
        self.tilt_rad = tilt_rad
        self.yaw_rad = yaw_rad
        self.cam_block_frames = cam_block_frames
        self.ros2_bridge = ros2_bridge
        self.follow_miss_thresh = follow_miss_thresh
        self.acq_miss_thresh = acq_miss_thresh
        self.scan_timeout = scan_timeout
        self.cam_stale_secs = cam_stale_secs
        self.cam_fusion = cam_fusion if cam_fusion in ("estimate", "point") else "estimate"
        self.telemetry = telemetry
        # Optional perception-scan capture (for --record figures): snapshot the
        # densest high-confidence FOLLOW scan (corrected robot-frame cloud + the
        # detected geometry) so the run can render real-data perception figures.
        self.capture_perception = False
        self._cap_best = None
        # Early one-shot perception-figure trigger: once a confident FOLLOW lock
        # has SETTLED (a few scans in), fire this callback ONCE with the capture
        # dict so the scan + figures are saved a few seconds into the run — not
        # held until exit (a crash mid-run then still leaves the figures).  The
        # callback runs in a background thread so matplotlib never blocks driving.
        self.perception_ready_cb = None
        self.perception_capture_after = 5   # qualifying FOLLOW scans before firing
        self._cap_qualify_count = 0
        self._perception_fired = False
        # Optional raw-scan streamer (for --record): saves the corrected
        # point-cloud time series to disk in a background thread so any moment
        # can be re-rendered offline.  None = disabled (zero overhead).
        self.scan_recorder = None

        self.acquire_conf = acquire_conf
        self.acquire_frames = acquire_frames
        self.row_end_conf = row_end_conf
        self.row_end_frames = row_end_frames
        self.row_end_min_dist = row_end_min_dist
        self.obstacle_clear_secs = obstacle_clear_secs
        self.row_end_green = row_end_green
        self.row_spacing = row_spacing
        self.headland_exit_dist = headland_exit_dist
        self.approach_speed = approach_speed
        self.approach_max_dist = approach_max_dist
        self.approach_acquire_frames = approach_acquire_frames
        self.post_turn_max_dist = post_turn_max_dist
        self.row_end_search_dist = row_end_search_dist
        self._approach_dist = 0.0
        self._search_dist = 0.0
        self.first_turn_sign = 1.0 if first_turn_sign >= 0 else -1.0
        self.headland_speed = headland_speed
        self.headland_turn_rate = headland_turn_rate
        # Perception-gated U-turn completion: keep arcing until the next row is
        # detected confidently aligned ahead for reacquire_frames scans.
        self.reacquire_conf = reacquire_conf
        self.reacquire_align = math.radians(reacquire_align_deg)
        self.reacquire_offset = reacquire_offset
        self.reacquire_frames = reacquire_frames
        # Real rotation (IMU) required before a perception lock may end the turn,
        # and the rotation at which the turn completes on heading alone.
        self.reacquire_min_turn = math.radians(reacquire_min_turn_deg)
        self.turn_complete_rad = math.radians(turn_complete_deg)
        self.reacquire_min_arc = reacquire_min_arc   # arc-length fallback (no IMU)
        self._reacq_count = 0

        # Closed-loop headland U-turn driver (odometry feedback).  Built only
        # when an odometry source is available; otherwise headland turns are
        # disabled and ROW_END goes straight to DONE.  The turn is fully
        # perception-closed: it arcs until the LiDAR re-acquires the next row
        # aligned ahead (gated by measured rotation), so no strip-spacing
        # parameter sizes it — the sensors decide where the next row is.
        self._headland_turn = None
        if self.odometry is not None:
            self._headland_turn = HeadlandTurn(
                self.odometry,
                exit_dist=headland_exit_dist,
                speed=headland_speed,
                turn_rate=headland_turn_rate,
                turn_radius=(headland_radius if headland_radius > 0.0 else None),
                heading_source=heading_source,
                scrub_comp=turn_scrub_comp,
                max_turn_frac=headland_arc_cap,
            )
        self.align_heading = align_heading
        self.align_thresh = align_thresh
        self.align_rate = align_rate
        self.max_align_frames = max_align_frames

        self.state = _S.ACQUIRE
        self.cmd = (0.0, 0.0)
        self._cmd_state = self.state       # state the last command was issued in
        self._stop = False
        self._acq_count = 0
        self._row_end_count = 0
        self._row_dist = 0.0
        self._rows_done = 0
        self._obstacle_clear_t: Optional[float] = None
        self._cam_block_count: int = 0
        self._cam_cloud_buf: list = []   # rolling 3-frame camera depth buffer
        self._follow_miss_count: int = 0  # consecutive low-conf scans while in FOLLOW
        self._acq_miss_count: int = 0     # consecutive low-conf scans while in ACQUIRE
        self._came_from_follow: bool = False  # ACQUIRE entered from FOLLOW (row-end escape)
        self._acq_rowend_count: int = 0   # consecutive empty-crop scans while in ACQUIRE
        self._post_turn: bool = False     # settling onto the next row after a headland turn
        self._post_turn_settle_dist: float = 2.0  # row_dist in FOLLOW that ends post-turn settling
        self._post_turn_dist: float = 0.0  # cumulative travel since the turn (settling guard)
        self._headland_abort_count: int = 0  # consecutive solid-crop frames during EXIT
        self.headland_abort_frames: int = 3  # frames of re-found crop to abort a turn
        self._last_green: Optional[float] = None  # latest camera green fraction (row-end cross-check)
        self._turn_sign = 1.0             # last headland turn direction (for status)
        self._t_prev = time.monotonic()

    # ------------------------------------------------------------------
    def _fuse_estimates(self, lidar_est: RowEstimate, vis_est) -> RowEstimate:
        """Weighted blend of LiDAR and visual estimates; camera capped at 50% of LiDAR weight."""
        lidar_conf = lidar_est.confidence
        vis_conf = vis_est.confidence if vis_est is not None else 0.0

        if vis_conf <= 0.0 or lidar_conf <= 0.0:
            return lidar_est

        # Camera weight capped at half the LiDAR weight.
        cam_w = min(vis_conf, lidar_conf * 0.5)
        total_w = lidar_conf + cam_w
        lidar_w = lidar_conf / total_w
        cam_w_norm = cam_w / total_w

        fused_offset = lidar_w * lidar_est.lateral_offset + cam_w_norm * vis_est.lateral_offset
        fused_heading = (lidar_w * lidar_est.heading_error
                         + cam_w_norm * vis_est.heading_error)
        # Confidence boost is scaled by cross-sensor agreement: two sensors
        # that AGREE corroborate each other; a camera that disagrees with the
        # LiDAR by 0.30 m should not make the fused estimate MORE confident.
        agreement = max(0.0, 1.0 - abs(vis_est.lateral_offset
                                       - lidar_est.lateral_offset) / 0.30)
        fused_conf = min(1.0, lidar_conf + vis_conf * 0.3 * agreement)

        return RowEstimate(
            heading_error=fused_heading,
            lateral_offset=fused_offset,
            confidence=fused_conf,
            row_end_confidence=lidar_est.row_end_confidence,
            n_points=lidar_est.n_points,
            valid=lidar_est.valid,
        )

    # ------------------------------------------------------------------
    async def run(self, lidar: LidarDriver) -> None:
        """Consume the LiDAR scan stream and drive the state machine.

        A scan-stall watchdog guards the loop: if no scan arrives within
        ``scan_timeout`` seconds (cable pulled, power loss, network drop) the
        navigator actively commands zero velocity while it waits, instead of
        silently blocking with the last non-zero twist still in effect.
        """
        self._t_prev = time.monotonic()
        self._lidar = lidar
        stream = lidar.scan_stream_np(with_intensity=self.capture_intensity)
        next_scan = None       # pending __anext__ task (survives watchdog timeouts)
        stall_warned = False
        while not self._stop:
            if next_scan is None:
                next_scan = asyncio.ensure_future(stream.__anext__())
            done, _pending = await asyncio.wait({next_scan}, timeout=self.scan_timeout)
            if not done:
                if not stall_warned:
                    stall_warned = True
                    print(f"\n[navigator] LiDAR stall — no scan for "
                          f"{self.scan_timeout:.1f}s; holding zero velocity")
                self.cmd = (0.0, 0.0)
                await self._drive(0.0, 0.0)
                continue
            task, next_scan = next_scan, None
            try:
                pts = task.result()
            except StopAsyncIteration:
                break
            if stall_warned:
                stall_warned = False
                print("\n[navigator] LiDAR stream recovered")

            now = time.monotonic()
            dt = min(max(now - self._t_prev, 1e-3), 0.5)
            self._t_prev = now
            self._t_scan = now                 # loop-time diagnostic (telemetry)
            self._fwd_cov = _forward_coverage(pts)

            # Split off intensity (column 3) as a PARALLEL array so the live
            # geometry pipeline stays exactly Nx3; intensity rides through the
            # same self-filter mask and is re-attached only for the recorder.
            intensity = None
            if self.capture_intensity and pts.ndim == 2 and pts.shape[1] >= 4:
                intensity = pts[:, 3]
                pts = pts[:, :3]

            # Drop the robot's own frame/crossbar: the centre-mounted LiDAR
            # sees its mounting structure as a dense return at ~0.5 m.
            # Without this it permanently trips the safety zones and the
            # robot never leaves OBSTACLE_WAIT.
            if len(pts):
                rng = np.hypot(pts[:, 0], pts[:, 1])
                keep = rng >= self.self_radius
                pts = pts[keep]
                if intensity is not None:
                    intensity = intensity[keep]
                # Optional SLAM mapping (added functionality, mapping-only):
                # hand the self-filtered, still-UNCORRECTED cloud to the SLAM
                # runner, which applies its own yaw/tilt and maps in a separate
                # thread.  O(1) here (stores latest); never blocks control.
                if self.slam is not None:
                    od = self.odometry
                    self.slam.submit(pts.copy(), None if od is None
                                     else (od.x, od.y, od.theta))
                # Order matters: yaw FIRST, then tilt.  The yaw aligns the cloud
                # to the robot frame so the subsequent tilt rotates about the
                # robot's left-right (X) axis — i.e. corrects a true nose-down
                # PITCH that flattens the forward ground ramp.  Applying tilt
                # first would rotate about the un-yawed sensor X axis, leaving a
                # residual ground ramp at any non-zero yaw (see
                # test_correction_order_matters).  The current forward-facing
                # mount is yaw 0 / ~15° tilt; the order still matters if yaw ≠ 0.
                # Must match the order in scripts/diag_birdseye.py.
                if self.yaw_rad != 0.0:
                    pts = yaw_correct_pts(pts, self.yaw_rad)
                if self.tilt_rad != 0.0:
                    pts = tilt_correct_pts(pts, self.tilt_rad)

            # --- Camera integration (runs BEFORE the LiDAR fit so that
            # point-level fusion can feed camera ground points into it) ---
            vis_est = None
            frame_l = frame_r = dep_l = dep_r = None
            if self.vis_detector is not None or self.depth_pts_left is not None or self.depth_pts_right is not None:
                frame_l = self.left_cam.get_latest() if self.left_cam is not None else None
                frame_r = self.right_cam.get_latest() if self.right_cam is not None else None
                # Staleness gate: a camera whose stream died keeps returning
                # its last frame forever.  Fusing a frozen frame holds the
                # visual lateral estimate and green fraction constant — the
                # green-fraction row-end veto in particular would then block
                # ROW_END indefinitely.  Treat old frames as "no camera".
                if (frame_l is not None
                        and now - frame_l.timestamp > self.cam_stale_secs):
                    frame_l = None
                if (frame_r is not None
                        and now - frame_r.timestamp > self.cam_stale_secs):
                    frame_r = None
                dep_l = frame_l.depth if frame_l is not None else None
                dep_r = frame_r.depth if frame_r is not None else None
                rgb_l = frame_l.rgb if frame_l is not None else None
                rgb_r = frame_r.rgb if frame_r is not None else None

                if self.vis_detector is not None:
                    vis_est = self.vis_detector.update(rgb_l, dep_l, rgb_r, dep_r)

            # --- Row fit: LiDAR-only, or pooled LiDAR+camera point fit ---
            # cam_fusion == "point": the tracker's metric ground points join
            # the LiDAR crop points in ONE weighted fit (single histogram /
            # peak pairing / PCA over all evidence).  Camera points fill
            # empty VLP-16 crop-ROI scans and the < 1.5 m self-filter blind
            # zone; their total mass is capped so a healthy LiDAR scan
            # always dominates.  The camera estimate is then NOT fused again
            # at the estimate level (that would double-count it).
            aux_xy = None
            if self.cam_fusion == "point" and self.vis_detector is not None:
                aux_xy = getattr(self.vis_detector, "last_ground_points", None)
            # Multi-scan accumulation (dense-canopy densification) for the ROW
            # FIT only: register the last n corrected scans into the current
            # frame using the PREVIOUS command as the motion since the last scan
            # (small, ~1.5 cm/scan; commanded ≈ actual over 0.1 s).  n=1 →
            # pts_fit is pts (pass-through).  The raw single `pts` still feeds the
            # safety monitor, bridge, capture and recorder below — obstacles must
            # not be smeared across scans.
            prev_lin, prev_ang = self.cmd
            pts_fit = self.accumulator.update(
                pts, d_fwd=max(0.0, prev_lin * dt), d_theta=prev_ang * dt)
            est = self.detector.update(pts_fit, aux_xy=aux_xy)
            if self.capture_perception:
                self._capture_perception(pts, est)
            if self.scan_recorder is not None:
                # Save the corrected geometry, re-attaching intensity as column 3
                # when captured (Nx4) so the recorded scans carry reflectance for
                # offline residue-strip discriminator work; live path stays Nx3.
                rec_pts = pts
                if intensity is not None and len(intensity) == len(pts):
                    rec_pts = np.column_stack((pts, intensity))
                meta = {
                    "state": self.state,
                    "lateral": float(est.lateral_offset),
                    "heading_deg": math.degrees(est.heading_error),
                    "conf": float(est.confidence),
                    "n": int(est.n_points),
                    "mono": time.monotonic(),
                }
                od = self.odometry
                if od is not None:
                    # Pose for rebuilding the map offline (no live SLAM needed).
                    meta.update(odom_x=od.x, odom_y=od.y,
                                odom_th_deg=math.degrees(od.theta))
                self.scan_recorder.submit(rec_pts, meta)

            # --- 3-D camera depth cloud: fill LiDAR blind zone ---
            # Projects depth images to 3D, merges with LiDAR cloud so that
            # SafetyMonitor.check() sees obstacles the LiDAR misses at < 1.5 m.
            cam_cloud = np.empty((0, 3), dtype=np.float32)  # current frame, for bridge
            if self.depth_pts_left is not None or self.depth_pts_right is not None:
                cam_frames = []
                if self.depth_pts_left is not None and dep_l is not None:
                    cl = self.depth_pts_left.project(dep_l)
                    if len(cl):
                        cam_frames.append(cl)
                if self.depth_pts_right is not None and dep_r is not None:
                    cr = self.depth_pts_right.project(dep_r)
                    if len(cr):
                        cam_frames.append(cr)
                if cam_frames:
                    cam_cloud = np.vstack(cam_frames)

            # Camera cloud self-filter: remove points within the robot's own
            # body envelope before the safety check.  Side-mounted cameras look
            # inward at 35° and see the robot's own gantry / delta arm overhead
            # at y ≈ 0.5–1.2 m, h ≈ 0.8–1.2 m — exactly matching the forward
            # and tire-zone obstacle criteria.  Applying the same planar-range
            # filter as LiDAR ensures the camera cloud only extends coverage
            # beyond the self-filter radius and never reports the robot itself.
            if len(cam_cloud) and self.cam_self_radius > 0:
                _rng = np.hypot(cam_cloud[:, 0], cam_cloud[:, 1])
                cam_cloud = cam_cloud[_rng >= self.cam_self_radius]

            # Debounce: accumulate camera cloud over a rolling 3-frame window.
            # A single noisy depth frame can't trigger OBSTACLE_WAIT on its own
            # — it must produce ≥ min_points across 3 consecutive scans.
            # Mirrors cam_block_frames=3 from the legacy strip-based detector.
            if len(cam_cloud):
                self._cam_cloud_buf.append(cam_cloud)
                if len(self._cam_cloud_buf) > 3:
                    self._cam_cloud_buf.pop(0)
            elif self._cam_cloud_buf:
                self._cam_cloud_buf.pop(0)

            cam_stable = (np.vstack(self._cam_cloud_buf)
                          if self._cam_cloud_buf else np.empty((0, 3), dtype=np.float32))
            safety_pts = pts
            if len(cam_stable):
                safety_pts = np.vstack([pts, cam_stable]) if len(pts) else cam_stable

            # Detrend the forward ground grade in the safety height test too, so
            # tall crop ahead on a slope is not read as an obstacle (uses the
            # detector's per-scan ground-slope estimate; 0 on flat ground).
            safety = self.safety.check(
                safety_pts,
                ground_slope=getattr(self.detector, "last_ground_slope", 0.0) or 0.0,
                canopy_top=getattr(self.detector, "last_canopy_top", None))

            # --- Legacy strip-based camera obstacle detection ---
            # Only runs when old DepthObstacleDetector objects are provided AND
            # the new 3D path is NOT active (backward compatibility).
            if (self.depth_pts_left is None and self.depth_pts_right is None
                    and self.vis_detector is not None):
                cam_raw_blocked = False
                cam_raw_reason = ""
                if self.depth_left is not None:
                    ds_l = self.depth_left.check(dep_l, "left")
                    if ds_l.blocked:
                        cam_raw_blocked = True
                        cam_raw_reason = ds_l.reason()
                if self.depth_right is not None:
                    ds_r = self.depth_right.check(dep_r, "right")
                    if ds_r.blocked:
                        cam_raw_blocked = True
                        reason_r = ds_r.reason()
                        cam_raw_reason = (cam_raw_reason + "," + reason_r
                                          if cam_raw_reason else reason_r)
                if cam_raw_blocked:
                    self._cam_block_count += 1
                else:
                    self._cam_block_count = 0
                if self._cam_block_count >= self.cam_block_frames:
                    safety.cam_blocked = True
                    safety.cam_reason = cam_raw_reason

            # Camera green fraction — corroborates LiDAR row-end so a single
            # sparse VLP-16 scan mid-row cannot trigger a false ROW_END while
            # the crop is still clearly visible to the cameras.
            self._last_green = (float(getattr(vis_est, "green_fraction", 0.0))
                                if vis_est is not None else None)

            # --- Sensor fusion: EKF or weighted average ---
            # With point-level fusion the camera evidence is already inside
            # `est`; feeding vis_est in again here would double-count it.
            if self.ekf is not None:
                prev_v, prev_w = self.cmd   # commanded last scan — best motion estimate
                self.ekf.predict(linear_vel=prev_v, angular_vel=prev_w, dt=dt)
                self.ekf.update_lidar(est)
                if vis_est is not None and self.cam_fusion != "point":
                    self.ekf.update_camera(vis_est)
                est = self.ekf.to_estimate(est)
            elif vis_est is not None and self.cam_fusion != "point":
                est = self._fuse_estimates(est, vis_est)

            linear, angular = self._step(est, safety, dt)
            if self.state in (_S.FOLLOW, _S.APPROACH) and self._cmd_state == self.state:
                linear = rate_limit_linear(linear, self.cmd[0], dt,
                                           self.accel_limit, self.decel_limit)
            self._cmd_state = self.state
            self.cmd = (linear, angular)

            # Centralised odometry integration: one tick per scan with the
            # command just issued.  FOLLOW accrues row distance from the
            # measured (or commanded-fallback) odometry delta; HEADLAND turns
            # read odometry directly for their closed-loop feedback.
            if self.odometry is not None:
                d_before = self.odometry.distance
                self.odometry.tick(linear, angular, dt)
                step = max(0.0, self.odometry.distance - d_before)
            else:
                step = max(0.0, linear * dt)
            if self.state == _S.FOLLOW:
                self._row_dist += step
            elif self.state == _S.APPROACH:
                self._approach_dist += step
            elif self.state == _S.ACQUIRE:
                # Creep-through-gap: distance searched forward since losing the
                # row (0 on a stationary startup ACQUIRE, which never creeps).
                self._search_dist += step
            # Cumulative travel since the U-turn until a stable down-row FOLLOW
            # is established — counts BOTH the APPROACH creep and any short,
            # un-settled FOLLOW segments.  Bounds how far the robot may search
            # for the next row before giving up, so it can never drive off the
            # end of the field hunting for a row that isn't there.
            if self._post_turn and self.state in (_S.FOLLOW, _S.APPROACH):
                self._post_turn_dist += step

            await self._drive(linear, angular)
            self._print_status(est, safety, linear, angular)
            if self.telemetry is not None:
                self.telemetry.log(self._telemetry_record(est, safety, linear, angular))
            if self.ros2_bridge:
                img_l = getattr(frame_l, "rgb", None) if frame_l is not None else None
                img_r = getattr(frame_r, "rgb", None) if frame_r is not None else None
                self._write_bridge(pts, safety_pts, cam_cloud, est, safety, linear, angular, img_l, img_r)

            if self.state == _S.DONE:
                break

        if next_scan is not None:
            next_scan.cancel()
        await self.stop()

    # ------------------------------------------------------------------
    def _step(self, est, safety, dt: float) -> tuple[float, float]:
        """Advance the state machine one scan; return (linear, angular)."""
        st = self.state

        # --- Safety override — only interrupt active motion states ---
        # ACQUIRE: usually stationary; entering OBSTACLE_WAIT while stationary
        # gains nothing and creates spurious halt cycles from intermittent depth
        # noise.  EXCEPTION: a came-from-FOLLOW ACQUIRE creeps forward
        # (creep-through-gap), so it must pause in place if something blocks the
        # path — but stay in ACQUIRE (don't burn the OBSTACLE_WAIT machinery).
        # HEADLAND states: pause-in-place rather than abandon the manoeuvre.
        if st == _S.ACQUIRE and self._came_from_follow and safety.blocked:
            return 0.0, 0.0
        if st in (_S.FOLLOW,) or st in _HEADLAND_STATES:
            if safety.blocked:
                if st in _HEADLAND_STATES:
                    return 0.0, 0.0
                self._enter(_S.OBSTACLE_WAIT)
                self._obstacle_clear_t = None
                return 0.0, 0.0

        if st == _S.ACQUIRE:
            return self._step_acquire(est)
        if st == _S.FOLLOW:
            return self._step_follow(est, dt)
        if st == _S.OBSTACLE_WAIT:
            return self._step_obstacle(safety, est)
        if st == _S.ROW_END:
            return self._step_row_end()
        if st == _S.HEADLAND:
            return self._step_headland(dt, est)
        if st == _S.APPROACH:
            return self._step_approach(est)
        return 0.0, 0.0   # DONE

    # ------------------------------------------------------------------
    def _row_end_reached(self, est) -> bool:
        """True when the crop has run out ahead.

        Requires the LiDAR crop-band to be sparse (high row_end_confidence) and,
        when cameras are active, the green fraction to also be low — so a single
        sparse VLP-16 scan mid-row cannot trigger a false ROW_END while soybean
        foliage is still clearly in view.
        """
        if self._row_dist < self.row_end_min_dist:
            return False
        if est.row_end_confidence < self.row_end_conf:
            return False
        if self._last_green is not None and self._last_green >= self.row_end_green:
            return False
        return True

    # ------------------------------------------------------------------
    def _step_acquire(self, est) -> tuple[float, float]:
        # Creep-through-gap row-end decision: if we dropped to ACQUIRE from
        # FOLLOW (we were on a row) and can't immediately re-lock, DON'T sit
        # still guessing "thinning patch vs row end" — a stationary sensor on a
        # sparse spot can't tell them apart and hangs/thrashes (field: bounced
        # ACQUIRE↔ROW_END↔HEADLAND at every thin spot).  Instead the robot creeps
        # slowly FORWARD (below) while it searches.  A real crop row that merely
        # THINNED re-appears within a couple of metres → the acquire counter
        # below re-locks it → FOLLOW.  A true ROW END stays empty for the whole
        # search distance → the row has really ended → ROW_END → headland.
        # Distance-based, so it is robust to the row_end_confidence flicker that
        # a scan-counter could never survive.
        if search_creep_reached_end(self._came_from_follow, self._search_dist,
                                    row_end_search_dist=self.row_end_search_dist):
            self._enter(_S.ROW_END)
            return 0.0, 0.0

        if self.ekf is not None:
            # EKF-aware: once the filter absorbs ≥2 real measurements its
            # std_lateral drops to ~0.04 m and stays below 0.08 m through
            # predict-only (empty-scan) steps.  Raw confidence oscillates
            # 0.70→0.35 on alternating full/empty VLP-16 scans, making the
            # old consecutive-frame counter reset indefinitely.
            frame_ok = self.ekf.converged
        else:
            frame_ok = est.confidence >= self.acquire_conf

        # Debounce: same principle as follow_miss_thresh. A single empty scan
        # decays EMA confidence below acquire_conf and would reset the 5-frame
        # counter that was at acq=4/5. Require acq_miss_thresh consecutive bad
        # scans before resetting, so one intermittent empty scan is absorbed
        # without losing accumulated progress.
        if frame_ok:
            self._acq_miss_count = 0
            self._acq_count += 1
        else:
            self._acq_miss_count += 1
            if self._acq_miss_count >= self.acq_miss_thresh:
                self._acq_count = 0
                self._acq_miss_count = 0
        if self._acq_count >= self.acquire_frames:
            align_frames = self._acq_count - self.acquire_frames
            # Pre-align: rotate in-place to reduce heading error before FOLLOW.
            # Timeout after max_align_frames — if the heading doesn't converge
            # (e.g. curved row, EKF measurement pulling heading back each scan),
            # enter FOLLOW anyway rather than blocking indefinitely.
            if (self.align_heading
                    and abs(est.heading_error) > self.align_thresh
                    and align_frames < self.max_align_frames):
                rate = self.align_rate
                w = max(-rate, min(rate, -est.heading_error * 2.0))
                return 0.0, w
            if align_frames >= self.max_align_frames and abs(est.heading_error) > self.align_thresh:
                print(f"\n[navigator] heading pre-align timeout "
                      f"(hdg={math.degrees(est.heading_error):+.1f}°) — entering FOLLOW")
            self._enter(_S.FOLLOW)
            # Do NOT reset _row_dist here: the only paths into ACQUIRE are
            # mid-row recoveries (FOLLOW lost lock, or an obstacle cleared) on
            # the SAME row — the robot has not moved back to the row start, so
            # wiping the accumulated down-row distance would corrupt row-end and
            # headland timing.  (A genuinely NEW row after a U-turn is reached
            # via HEADLAND/APPROACH -> FOLLOW, which reset _row_dist explicitly;
            # at boot _row_dist is already 0.)  This previously reset on every
            # transient obstacle pause, so a field with grown crop tripping the
            # forward zone never accumulated row distance.
            self._row_end_count = 0
            self._search_dist = 0.0
            return 0.0, 0.0
        # Not re-locked yet.  A came-from-FOLLOW ACQUIRE CREEPS forward to search
        # for the row continuing past a thin spot / small gap (bounded above by
        # row_end_search_dist → ROW_END).  A startup / post-obstacle ACQUIRE stays
        # stationary (it has not been following a row, so there is nothing to
        # creep toward).  Straight creep only — the sparse estimate is too
        # unreliable to steer on; FOLLOW corrects the offset once it re-locks.
        if self._came_from_follow:
            return self.approach_speed, 0.0
        return 0.0, 0.0

    def _step_follow(self, est, dt: float) -> tuple[float, float]:
        # Post-turn settling: once we have driven a solid distance down the new
        # row, the lock is established — stop treating early losses specially.
        if self._post_turn and self._row_dist >= self._post_turn_settle_dist:
            self._post_turn = False

        if self._row_end_reached(est):
            self._row_end_count += 1
        else:
            self._row_end_count = 0
        if self._row_end_count >= self.row_end_frames:
            self._enter(_S.ROW_END)
            return 0.0, 0.0

        # Debounce low-confidence scans: the VLP-16 routinely produces 1–3
        # empty crop-ROI scans per second due to beam-angle variation between
        # 10 Hz rotations.  A single empty scan decays EMA confidence by ×0.75
        # per _decay(); dropping to ACQUIRE immediately causes rapid
        # FOLLOW→ACQUIRE→FOLLOW cycling (seen in warehouse cardboard tests).
        #
        # Policy: tolerate up to follow_miss_thresh consecutive sub-threshold
        # scans by stopping motion (v=0, ω=0) and waiting; only abort to
        # ACQUIRE when the gap is long enough to indicate genuine row loss.
        # EKF path: same counter but with a lower effective threshold when the
        # filter uncertainty is small.
        min_conf = self.controller.min_confidence
        if self.ekf is not None and self.ekf.std_lateral < 0.08:
            min_conf = max(0.12, min_conf - 0.20)

        if est.confidence < min_conf:
            self._follow_miss_count += 1
            # Crop running out trips BOTH the row-end signal and the miss
            # counter at once, so the loss must be classified.  A REAL row end
            # needs a long CONTINUOUS crop absence (row_end_frames); a brief
            # dropout on a slope keeps reappearing and resets the counter, so it
            # can never reach that and fake a headland turn.  A non-row-end loss
            # (crop still partly present) re-acquires after follow_miss_thresh.
            is_end = follow_loss_is_row_end(
                self._row_dist, est.row_end_confidence,
                row_end_min_dist=self.row_end_min_dist,
                row_end_conf=self.row_end_conf)
            action = follow_loss_action(
                self._follow_miss_count, is_end,
                row_end_frames=self.row_end_frames,
                follow_miss_thresh=self.follow_miss_thresh)
            # Still settling onto the row just after a headland turn?  A
            # marginal early loss should keep creeping forward (APPROACH), not
            # stall in a stationary ACQUIRE that can never improve a sparse,
            # half-in-ROI view of the new row.
            action = post_turn_loss_action(action, self._post_turn, is_end)
            if action == "ROW_END":
                self._follow_miss_count = 0
                self._enter(_S.ROW_END)
                return 0.0, 0.0
            if action == "APPROACH":
                self._follow_miss_count = 0
                self._acq_count = 0
                self._enter(_S.APPROACH)
                return 0.0, 0.0
            if action == "ACQUIRE":
                self._follow_miss_count = 0
                self._enter(_S.ACQUIRE)
                self._acq_count = 0
                return 0.0, 0.0
            # WAIT: pause in FOLLOW (v=0), wait for the row to reappear.
            return 0.0, 0.0
        self._follow_miss_count = 0

        # Row distance is integrated centrally in run() from odometry.
        return self.controller.compute(est)

    def _step_obstacle(self, safety, est) -> tuple[float, float]:
        # If the crop has ended while waiting for the obstacle to clear,
        # transition to ROW_END.  This handles the common end-of-row case
        # where the row terminates at a wall: the obstacle will never clear,
        # but the crop has already disappeared — the row IS done.
        if self._row_end_reached(est):
            self._row_end_count += 1
        else:
            self._row_end_count = 0
        if self._row_end_count >= self.row_end_frames:
            self._enter(_S.ROW_END)
            return 0.0, 0.0

        if safety.blocked:
            self._obstacle_clear_t = None
        else:
            if self._obstacle_clear_t is None:
                self._obstacle_clear_t = time.monotonic()
            elif time.monotonic() - self._obstacle_clear_t >= self.obstacle_clear_secs:
                self._enter(_S.ACQUIRE)
                self._acq_count = 0
        return 0.0, 0.0

    def _step_row_end(self) -> tuple[float, float]:
        self._rows_done += 1
        if (self.headland and self._rows_done < self.rows
                and self._headland_turn is not None):
            # Serpentine coverage: alternate turn direction each row, starting
            # from first_turn_sign (+1 = right).  rows_done is now 1 after the
            # first row → odd → first_turn_sign; 2 → even → opposite; …
            self._turn_sign = self.first_turn_sign * (
                1.0 if self._rows_done % 2 == 1 else -1.0)
            self._headland_turn.begin(self._turn_sign)
            self._headland_abort_count = 0
            self._reacq_count = 0
            self._enter(_S.HEADLAND)
        else:
            self._enter(_S.DONE)
        return 0.0, 0.0

    def _step_headland(self, dt: float, est=None) -> tuple[float, float]:
        """Closed-loop headland U-turn (odometry feedback via HeadlandTurn)."""
        if self._headland_turn is None:
            self._enter(_S.DONE)
            return 0.0, 0.0

        # Blind-spot guard: the VLP-16 is blind inside ~1.5 m, so a brief sparse
        # patch (or the last plants sitting in the near zone) can read as a row
        # end.  The turn opens with a straight EXIT leg — drive that little bit
        # of extra distance forward and, if the SAME row comes back into the ROI,
        # the row had NOT actually ended: abort the turn and resume FOLLOW.
        # Only during EXIT (before any rotation), so an abort never leaves the
        # robot half-turned.
        #
        # CRITICAL — the reappeared crop must be a genuinely ALIGNED, CENTRED row
        # (small heading, small offset), not just "any crop at conf≥0.35".  At a
        # REAL row end a dense field still returns plenty of crop — the headland
        # margin, the adjacent rows, or the just-ended row seen at an angle — but
        # it comes back MISALIGNED (field log: conf 0.5 at hdg +34–55°, lat
        # −0.40).  The old guard keyed only off confidence, so it aborted every
        # turn on that clutter and the robot never turned — it drove diagonally
        # across the headland instead.  Requiring alignment means only a row that
        # truly continues straight ahead (where the robot was already pointing —
        # the real blind-spot case) aborts the turn.
        if (est is not None and self._headland_turn.phase == "EXIT"
                and headland_exit_row_continues(
                    est.valid, est.confidence, est.heading_error, est.lateral_offset,
                    conf_thresh=self.reacquire_conf,
                    align_thresh=self.reacquire_align,
                    offset_thresh=self.reacquire_offset)):
            self._headland_abort_count += 1
            if self._headland_abort_count >= self.headland_abort_frames:
                print(f"\n[navigator] row end was a LiDAR blind-spot gap — crop "
                      f"reappeared during EXIT; resuming FOLLOW.")
                self._headland_abort_count = 0
                self._rows_done = max(0, self._rows_done - 1)  # undo the row-end count
                self._enter(_S.FOLLOW)
                self._row_end_count = 0
                self._follow_miss_count = 0
                return self.controller.compute(est)
        else:
            self._headland_abort_count = 0

        # Step the arc first so arc length and the IMU heading accumulation are
        # current for the completion checks below.
        linear, angular = self._headland_turn.step(dt)

        if self._headland_turn.done and self._headland_turn.capped:
            # Drove the whole turn budget without completing — field edge / no
            # next row.  Stop rather than spin or drive on blindly.
            print(f"\n[navigator] headland: turn budget spent (arc "
                  f"{self._headland_turn.arc_len:.1f} m) without completing — "
                  f"stopping (field edge?).")
            self._enter(_S.DONE)
            return 0.0, 0.0

        if self._headland_turn.phase == "ARC":
            # How far the robot has REALLY rotated.  The IMU/filter heading
            # (relative change) is reliable through wheel slip; if it isn't
            # live, fall back to a long arc-length window (the open-loop arc
            # under-rotates, so this is only a coarse guard).
            if self._headland_turn.heading_tracking:
                rot = self._headland_turn.heading_rotation
                turned_enough = rot >= self.reacquire_min_turn
                heading_complete = rot >= self.turn_complete_rad
            else:
                turned_enough = self._headland_turn.arc_len >= self.reacquire_min_arc
                heading_complete = False

            # Heading says we've come ~180° around but perception hasn't locked
            # the row yet (e.g. the strip isn't dead-ahead): hand to APPROACH to
            # creep forward and acquire it, rather than over-rotating.
            if heading_complete:
                print(f"\n[navigator] U-turn: ~180° rotation reached "
                      f"({math.degrees(self._headland_turn.heading_rotation):.0f}° IMU) "
                      f"— APPROACHing the next row.")
                self._headland_turn.finish()
                self._reacq_count = 0
                self._acq_count = 0
                self._approach_dist = 0.0
                self._post_turn = True
                self._post_turn_dist = 0.0
                self._enter(_S.APPROACH)
                return 0.0, 0.0

            # Perception lock ends the turn early ONLY after we have really
            # turned most of the way (turned_enough) — so a confident grass
            # detection at ~90° can no longer end the turn on the wrong feature.
            if (est is not None and turned_enough
                    and turn_reacquired(
                        est.valid, est.confidence, est.heading_error,
                        est.lateral_offset,
                        reacquire_conf=self.reacquire_conf,
                        align_thresh=self.reacquire_align,
                        offset_thresh=self.reacquire_offset)):
                self._reacq_count += 1
            else:
                self._reacq_count = 0
            if self._reacq_count >= self.reacquire_frames:
                print(f"\n[navigator] U-turn: next row re-acquired aligned ahead "
                      f"(arc {self._headland_turn.arc_len:.1f} m, "
                      f"{math.degrees(self._headland_turn.heading_rotation):.0f}° IMU) "
                      f"— entering FOLLOW.")
                self._headland_turn.finish()
                self._reacq_count = 0
                self._enter(_S.FOLLOW)
                self._row_dist = 0.0
                self._row_end_count = 0
                self._follow_miss_count = 0
                self._post_turn = True
                self._post_turn_dist = 0.0
                return self.controller.compute(est)

        return linear, angular

    def _step_approach(self, est) -> tuple[float, float]:
        """Drive forward into the next row until perception locks on.

        After the U-turn the robot sits at the headland margin pointing down
        the next row but with no crop yet in the ROI.  Creep straight forward
        (the closed-loop turn left it roughly aligned) and hand off to FOLLOW
        as soon as the row is solidly detected; FOLLOW's pure-pursuit then
        corrects any residual lateral error.  Bounded by approach_max_dist so a
        genuinely missing next row (field edge / overshoot) stops the robot
        rather than driving on forever.
        """
        # Cumulative settling guard: if the robot has travelled the whole
        # post-turn budget (APPROACH creep + any short FOLLOW segments) without
        # establishing a stable down-row FOLLOW, the next row isn't there —
        # stop rather than keep driving off the end of the field.
        if self._post_turn and self._post_turn_dist >= self.post_turn_max_dist:
            print(f"\n[navigator] post-turn: no stable row within "
                  f"{self.post_turn_max_dist:.1f} m of the U-turn — stopping "
                  f"(field edge / turn overshoot).")
            self._enter(_S.DONE)
            return 0.0, 0.0
        if est.confidence >= self.acquire_conf and est.valid:
            self._acq_count += 1
        else:
            self._acq_count = 0
        action = approach_action(
            self._acq_count, self._approach_dist,
            approach_acquire_frames=self.approach_acquire_frames,
            approach_max_dist=self.approach_max_dist)
        if action == "FOLLOW":
            self._enter(_S.FOLLOW)
            self._row_dist = 0.0
            self._row_end_count = 0
            self._follow_miss_count = 0
            return 0.0, 0.0
        if action == "STOP":
            print(f"\n[navigator] APPROACH: no next row within "
                  f"{self.approach_max_dist:.1f} m — stopping (field edge?).")
            self._enter(_S.DONE)
            return 0.0, 0.0
        return self.approach_speed, 0.0

    # ------------------------------------------------------------------
    def _enter(self, state: str) -> None:
        if state != self.state:
            prev_state = self.state
            if state == _S.FOLLOW:
                self._follow_miss_count = 0
                est_hdg = ""
                if self.ekf is not None:
                    est_hdg = f" (hdg={math.degrees(self.ekf._x[1]):.1f}°)" if hasattr(self.ekf, '_x') else ""
                print(f"\n[navigator] {prev_state} -> {state}{est_hdg}")
            else:
                print(f"\n[navigator] {prev_state} -> {state}")
            if state == _S.ACQUIRE:
                # Remember whether we arrived here by LOSING a row we were
                # following (vs starting up / post-turn): only then may ACQUIRE
                # escape to ROW_END on a sustained empty crop band.
                self._came_from_follow = (prev_state == _S.FOLLOW)
                self._acq_rowend_count = 0
                self._search_dist = 0.0        # creep-through-gap distance meter
            if state == _S.ACQUIRE and self.ekf is not None:
                # Don't reset EKF when resuming from OBSTACLE_WAIT — the robot
                # was stationary, so the EKF state (heading, lateral) is still
                # valid.  Resetting here caused the next sparse scan to corrupt
                # the heading estimate (high post-reset uncertainty accepted a
                # noisy +31° measurement, sending the robot into a spiral).
                if prev_state != _S.OBSTACLE_WAIT:
                    self.ekf.reset()
            if state == _S.HEADLAND and prev_state != _S.HEADLAND:
                if hasattr(self.detector, "begin_turn"):
                    self.detector.begin_turn()
            elif prev_state == _S.HEADLAND and state != _S.HEADLAND:
                if hasattr(self.detector, "end_turn"):
                    self.detector.end_turn()
                # A turn that re-acquires the next row ends straight in FOLLOW
                # (no APPROACH), which skipped the controller reset below: MPC's
                # drift observer / plan, RL's drift integrator and pursuit's
                # integral carried over from the previous row, driven in the
                # opposite direction.
                if state == _S.FOLLOW and hasattr(self.controller, "reset"):
                    self.controller.reset()
            if state == _S.APPROACH and prev_state == _S.HEADLAND:
                # New row: the smoothed estimates accumulated while the ROI
                # swept across the headland are garbage; without a reset their
                # outlier gates fight the first detections of the next row.
                if self.ekf is not None:
                    self.ekf.reset()
                if hasattr(self.detector, "reset"):
                    self.detector.reset()
                # Drop scans buffered while the ROI swept across the headland so
                # the next row is not densified with the previous row's geometry.
                self.accumulator.reset()
                if self.vis_detector is not None and hasattr(self.vis_detector, "reset"):
                    self.vis_detector.reset()
                # Clear stateful controller memory (MPC plan/observers, RL drift
                # integrator + prev-action) so the new row starts without stale
                # cross-slope bias carried over the turn.
                if hasattr(self.controller, "reset"):
                    self.controller.reset()
        self.state = state

    async def _drive(self, linear: float, angular: float) -> None:
        """Send the command to the canbus, unless in perception-only mode."""
        if self.canbus is None or not self.auto:
            return
        try:
            await self.canbus.send_twist(linear, angular)
        except asyncio.TimeoutError:
            pass  # canbus not responding yet; will retry next cycle
        except Exception as exc:
            print(f"\n[navigator] twist send failed: {exc}")

    async def stop(self) -> None:
        """Halt the robot and end the run loop."""
        self._stop = True
        if self.canbus is not None:
            try:
                await self.canbus.stop()
            except Exception:
                pass

    # ------------------------------------------------------------------
    def _write_bridge(
        self,
        lidar_pts: np.ndarray,
        fused_pts: np.ndarray,
        cam_pts: np.ndarray,
        est,
        safety,
        linear: float,
        angular: float,
        img_left: Optional[np.ndarray] = None,
        img_right: Optional[np.ndarray] = None,
    ) -> None:
        """Write scan + nav status to /dev/shm/ for the ROS2 bridge container.

        lidar_pts : LiDAR-only cloud (self-filtered, tilt-corrected).
        fused_pts : LiDAR + camera merged — what SafetyMonitor used.
        cam_pts   : camera-only 3D cloud — shown as orange /camera_points.
        img_left  : left OAK-D BGR image (HxWx3 uint8) or None.
        img_right : right OAK-D BGR image (HxWx3 uint8) or None.
        """
        try:
            def _write_pts(arr: np.ndarray, path: str) -> None:
                f32 = arr.astype(np.float32)
                raw = struct.pack("<i", len(f32)) + (f32.tobytes() if len(f32) else b"")
                tmp = path + ".tmp"
                with open(tmp, "wb") as fp:
                    fp.write(raw)
                os.rename(tmp, path)

            _write_pts(lidar_pts, "/dev/shm/vidalia_lidar_pts.bin")
            _write_pts(fused_pts, "/dev/shm/vidalia_pts.bin")
            _write_pts(cam_pts,   "/dev/shm/vidalia_cam_pts.bin")

            # --- camera images (BGR HxWx3 uint8) ---
            if img_left is not None and img_left.ndim == 3:
                _write_shm_bgr(img_left,  "/dev/shm/vidalia_img_left.bin")
            if img_right is not None and img_right.ndim == 3:
                _write_shm_bgr(img_right, "/dev/shm/vidalia_img_right.bin")

            # --- navigation status (JSON) ---
            status = {
                "state":              self.state,
                "heading_error":      float(est.heading_error),
                "lateral_offset":     float(est.lateral_offset),
                "confidence":         float(est.confidence),
                "row_end_confidence": float(est.row_end_confidence),
                "n_points":           int(est.n_points),
                "linear_vel":         float(linear),
                "angular_vel":        float(angular),
                "forward_blocked":    bool(safety.forward_blocked),
                "left_tire_blocked":  bool(safety.left_tire_blocked),
                "right_tire_blocked": bool(safety.right_tire_blocked),
                "cam_blocked":        bool(safety.cam_blocked),
                "nearest_forward":    float(safety.nearest_forward)
                                      if safety.nearest_forward < 99.0 else 99.0,
                "rows_done":          int(self._rows_done),
                "rows_total":         int(self.rows),
                "row_dist":           float(self._row_dist),
                "acq_count":          int(self._acq_count),
                "acquire_frames":     int(self.acquire_frames),
                "ekf_std_lat":        float(self.ekf.std_lateral) if self.ekf is not None else 0.0,
                "ekf_std_hdg":        float(self.ekf.std_heading) if self.ekf is not None else 0.0,
                "ekf_converged":      bool(self.ekf.converged)    if self.ekf is not None else False,
                "ts":                 time.monotonic(),
            }
            tmp2 = "/dev/shm/vidalia_status_tmp.json"
            with open(tmp2, "w") as f:
                json.dump(status, f)
            os.rename(tmp2, "/dev/shm/vidalia_status.json")
        except OSError:
            pass  # /dev/shm not available or full — bridge is optional

    def _capture_perception(self, pts, est) -> None:
        """Keep the densest high-confidence scan for the --record figures, and
        fire the early one-shot render callback once the lock has settled.

        Stores the corrected robot-frame cloud + the detected strip-centre
        geometry; never raises into the control loop."""
        try:
            if pts is None or not getattr(est, "valid", False):
                return
            conf = float(est.confidence)
            n = int(getattr(est, "n_points", len(pts)))
            if conf < 0.70:
                return
            # Track the densest confident scan (used for the exit fallback and
            # as the payload the moment the early trigger fires).
            if self._cap_best is None or n > self._cap_best["n"]:
                self._cap_best = {
                    "pts": np.asarray(pts, dtype=np.float32).copy(),
                    "lateral": float(est.lateral_offset),
                    "heading_deg": float(math.degrees(est.heading_error)),
                    "spacing": float(getattr(self.detector, "spacing_estimate",
                                             getattr(self.detector, "row_spacing", 0.76))),
                    "confidence": conf, "n": n,
                }
            # Early one-shot fire: after a few confident FOLLOW scans (settled
            # lock), hand the best-so-far capture to the render callback in a
            # background thread, ONCE per run.
            self._cap_qualify_count += 1
            if (not self._perception_fired
                    and self.perception_ready_cb is not None
                    and self._cap_qualify_count >= self.perception_capture_after):
                self._perception_fired = True
                cap = dict(self._cap_best)
                threading.Thread(target=self._fire_perception_cb, args=(cap,),
                                 daemon=True, name="perceptfig").start()
        except Exception:
            pass

    def _fire_perception_cb(self, cap) -> None:
        """Run the early perception-render callback off the control loop."""
        try:
            self.perception_ready_cb(cap)
        except Exception:
            pass

    @property
    def perception_fired(self) -> bool:
        """True once the early perception render has been triggered."""
        return self._perception_fired

    @property
    def perception_capture(self):
        """The captured representative scan dict (or None)."""
        return self._cap_best

    def _telemetry_record(self, est, safety, linear: float, angular: float) -> dict:
        """Flat per-scan record for the JSONL run logger (one dict per scan)."""
        gs = getattr(self.detector, "last_ground_slope", 0.0) or 0.0
        rec = {
            "state":          self.state,
            "conf":           round(float(est.confidence), 4),
            "n":              int(est.n_points),
            "lateral":        round(float(est.lateral_offset), 4),
            "heading_deg":    round(math.degrees(est.heading_error), 3),
            "row_end_conf":   round(float(est.row_end_confidence), 4),
            "grade_deg":      round(math.degrees(math.atan(gs)), 3),
            "roll_deg":       round(math.degrees(math.atan(getattr(self.detector, "last_ground_roll", 0.0) or 0.0)), 3),
            "drop_m":         round(float(getattr(self.detector, "last_ground_shift", 0.0) or 0.0), 3),
            "dense":          bool(getattr(self.detector, "last_dense", False)),
            "tall_frac":      round(float(getattr(self.detector, "last_tall_frac", 0.0) or 0.0), 3),
            "mode":           str(getattr(self.detector, "last_mode", "density")),
            "reliability":    round(float(getattr(self.detector, "last_reliability", 0.0) or 0.0), 3),
            "lin_cmd":        round(float(linear), 4),
            "ang_cmd":        round(float(angular), 4),
            "fwd_blocked":    bool(safety.forward_blocked),
            "ltire_blocked":  bool(safety.left_tire_blocked),
            "rtire_blocked":  bool(safety.right_tire_blocked),
            "cam_blocked":    bool(safety.cam_blocked),
            "nearest_fwd":    round(float(safety.nearest_forward), 3) if safety.nearest_forward < 99.0 else 99.0,
            "rows_done":      int(self._rows_done),
            "rows_total":     int(self.rows),
            "row_dist":       round(float(self._row_dist), 3),
            "acq":            int(self._acq_count),
            "sp":             round(float(getattr(self.detector, "spacing_estimate",
                                                  getattr(self.detector, "row_spacing", 0.0))), 3),
        }
        if getattr(self.detector, "bed_rows", 0) >= 2:
            # Raised-bed (onion) mode diagnostics: bed-surface floor under the
            # crop band, the soil-edge bed centre, and the ROI box rotation.
            sc = getattr(self.detector, "last_soil_centre", None)
            rec["bed_floor_m"] = round(float(getattr(self.detector, "last_bed_floor", 0.0) or 0.0), 3)
            rec["soil_centre"] = None if sc is None else round(float(sc), 3)
            rec["roi_rot_deg"] = round(math.degrees(getattr(self.detector, "last_roi_rot", 0.0) or 0.0), 1)
            rec["bed_contrast_m"] = round(float(getattr(self.detector, "last_bed_contrast", 0.0) or 0.0), 3)
            # Growth-stage diagnostics (2026-10 all-stage rework).
            ct = getattr(self.detector, "last_canopy_top", None)
            rec["canopy_top_m"] = None if ct is None else round(float(ct), 3)
            rec["soil_visible"] = bool(getattr(self.detector, "last_soil_visible", False))
            rec["view_q"] = round(float(getattr(self.detector, "last_view_quality", 1.0)), 2)
            rec["view_n"] = int(getattr(self.detector, "_view_n", 0) or 0)
            rec["sector_gap"] = bool(getattr(self.detector, "last_sector_gap", False))
            rec["half_scan"] = bool(getattr(self.detector, "last_half_scan", False))
            rec["comb_ratio"] = round(float(getattr(self.detector, "last_comb_ratio", 0.0)), 2)
            rec["crop_locked"] = bool(getattr(self.detector, "_crop_locked", False))
            rec["fwd_obs_h"] = round(float(getattr(self.safety, "last_forward_height", 0.0)), 2)
        # Scan health (2026-11-06 half-scans): packets in this revolution, its
        # age when processing started, scans the reader skipped so far, the
        # share of forward 5° slices with returns, and this loop's compute time.
        info = getattr(getattr(self, "_lidar", None), "last_scan_info", None) or {}
        if info:
            rec["pkts"] = int(info.get("packets", 0))
            rec["scan_age_ms"] = info.get("age_ms")
            rec["lidar_skipped"] = info.get("skipped")
            rec["scan_partial"] = bool(info.get("partial", False))
        rec["fwd_cov"] = round(float(getattr(self, "_fwd_cov", 1.0)), 2)
        od = self.odometry
        if od is not None:
            # Wheel-odometry pose + the velocity it integrated, so the field map
            # can be rebuilt offline from the saved scans (live SLAM off).
            try:
                rec["odom_x"] = round(float(od.x), 4)
                rec["odom_y"] = round(float(od.y), 4)
                rec["odom_th_deg"] = round(math.degrees(float(od.theta)), 3)
                rec["v_meas"] = round(float(getattr(od, "last_speed", 0.0)), 4)
                rec["w_meas"] = round(float(getattr(od, "last_angular", 0.0)), 4)
                rec["odom_src"] = getattr(od, "last_source", "")
            except Exception:
                pass
        t_scan = getattr(self, "_t_scan", None)
        if t_scan is not None:
            rec["loop_ms"] = round((time.monotonic() - t_scan) * 1000.0, 1)
        if self.state in _HEADLAND_STATES:
            rec["approach_dist"] = round(float(self._approach_dist), 3)
            rec["post_turn"] = bool(self._post_turn)
        if self.state == _S.HEADLAND and self._headland_turn is not None:
            t = self._headland_turn
            rec["turn_phase"] = t.phase
            rec["turn_dir"] = "R" if t.turn_sign >= 0 else "L"
            if t.phase == "ARC":
                rec["turn_rot_deg"] = round(math.degrees(t.heading_rotation), 1)
                rec["turn_arc_m"] = round(t.arc_len, 3)
                rec["turn_src"] = t.heading_source_name
                rec["turn_imu_frozen"] = bool(t.imu_frozen)
                rec["reacq"] = int(self._reacq_count)
        hs = getattr(self._headland_turn, "heading_source", None) \
            if self._headland_turn is not None else None
        if hs is not None and getattr(hs, "available", False):
            rec["filt_hdg_deg"] = round(math.degrees(float(hs.heading)), 2)
            rec["filt_fresh"] = bool(getattr(hs, "fresh", False))
        if self.ekf is not None:
            rec["ekf_std_lat"] = round(float(self.ekf.std_lateral), 4)
            rec["ekf_conv"] = bool(self.ekf.converged)
        return rec

    def _print_status(self, est, safety, linear: float, angular: float) -> None:
        cam_active = self.vis_detector is not None
        depth3d = self.depth_pts_left is not None or self.depth_pts_right is not None
        ekf_active = self.ekf is not None
        suffix = ""
        if cam_active:
            suffix += "+CAMpt" if self.cam_fusion == "point" else "+CAM"
        if depth3d:
            suffix += "+3D"
        if ekf_active:
            suffix += "+EKF"
        mode = ("AUTO" if self.auto else "PERC") + suffix
        deg = math.degrees(est.heading_error)
        ekf_str = ""
        if ekf_active and self.ekf is not None:
            ekf_str = f" σ={self.ekf.std_lateral:.3f}"
        # Show the live ground grade being detrended (only when non-zero) so a
        # field operator can confirm the terrain-adaptive band is engaging.
        grade_str = ""
        _gs = getattr(self.detector, "last_ground_slope", 0.0)
        if _gs:
            grade_str += f" grade={math.degrees(math.atan(_gs)):+.0f}°"
        _gr = getattr(self.detector, "last_ground_roll", 0.0)
        if _gr:
            grade_str += f" roll={math.degrees(math.atan(_gr)):+.0f}°"
        _sh = getattr(self.detector, "last_ground_shift", 0.0)
        if _sh:
            grade_str += f" drop={_sh:+.2f}m"
        # Dense/tall-canopy regime: the canopy-height expert is in play; show the
        # arbiter's winning expert (density/canopy) so the operator sees the
        # growth-stage adaptation live.
        if getattr(self.detector, "last_dense", False):
            grade_str += (f" DENSE({getattr(self.detector, 'last_tall_frac', 0.0):.0%})"
                          f"→{getattr(self.detector, 'last_mode', 'density')}")
        # Live self-calibrated row spacing (dual-row) so the operator can see it
        # converge to the field's actual spacing — no need to measure/pass it.
        if getattr(self.detector, "dual_row", False):
            grade_str += f" sp={getattr(self.detector, 'spacing_estimate', 0.0):.2f}m"
        if getattr(self.detector, "bed_rows", 0) >= 2:
            grade_str += f" bed={getattr(self.detector, 'last_bed_floor', 0.0):.2f}m"
            # Bare-bed relief tracker: show the bed-above-furrow contrast and
            # flag when the robot is steering by the bed shape (crop invisible).
            rel = getattr(self.detector, "last_bed_contrast", 0.0)
            if rel:
                grade_str += f" rel={rel * 100:.0f}cm"
            ct = getattr(self.detector, "last_canopy_top", None)
            if ct is not None and ct > 0.15:
                grade_str += f" canopy={ct:.2f}m"
            vq = getattr(self.detector, "last_view_quality", 1.0)
            if vq < 1.0:
                grade_str += f" VIEW={vq:.0%}"
            if getattr(self.detector, "last_mode", "") == "shape":
                grade_str += "[BED-SHAPE]"
            elif getattr(self.detector, "last_mode", "") == "no-bed":
                grade_str += "[BED-END]"
        if self.state == _S.ACQUIRE:
            align_frames = self._acq_count - self.acquire_frames
            if align_frames > 0:
                acq_str = (f" ALIGN {align_frames}/{self.max_align_frames}"
                           f"({math.degrees(est.heading_error):+.1f}°)")
            elif self._came_from_follow:
                # creep-through-gap: searching forward for the row past a thin spot
                acq_str = (f" SEARCH {self._search_dist:.1f}/{self.row_end_search_dist:.1f}m"
                           f" acq={self._acq_count}/{self.acquire_frames}")
            else:
                acq_str = f" acq={self._acq_count}/{self.acquire_frames}"
        elif self.state == _S.HEADLAND and self._headland_turn is not None:
            turn_dir = "R" if self._headland_turn.turn_sign >= 0 else "L"
            if self._headland_turn.phase == "ARC":
                rot_deg = math.degrees(self._headland_turn.heading_rotation)
                src = self._headland_turn.heading_source_name
                arc = (f" rot={rot_deg:.0f}°[{src}] arc={self._headland_turn.arc_len:.1f}m"
                       f" reacq={self._reacq_count}/{self.reacquire_frames}")
            else:
                arc = ""
            acq_str = (f" {turn_dir}-UTURN:{self._headland_turn.phase}{arc}")
        elif self.state == _S.APPROACH:
            tag = "SETTLE" if self._post_turn else "ENTER"
            acq_str = (f" {tag} {self._approach_dist:.1f}/{self.approach_max_dist:.1f}m"
                       f" acq={self._acq_count}/{self.approach_acquire_frames}")
        else:
            acq_str = ""
        line = (
            f"\r[{mode}] {self.state:11s} | "
            f"hdg={deg:+5.1f}° off={est.lateral_offset:+5.2f}m "
            f"conf={est.confidence:.2f} end={est.row_end_confidence:.2f} "
            f"n={est.n_points:4d}{ekf_str}{grade_str}{acq_str} | "
            f"row={self._rows_done}/{self.rows} d={self._row_dist:4.1f}m | "
            f"safe={safety.reason():14s} | "
            f"cmd v={linear:+.2f} w={angular:+.2f}   "
        )
        print(line, end="", flush=True)
