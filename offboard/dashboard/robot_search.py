"""Qualified live adapter for the dashboard's fixed-view search."""
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time

import cv2
import numpy as np

from search import CLEAR, UNKNOWN, VISIBLE, Observation, Region, View


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def load_layout(path):
    layout = read_json(path)
    if not layout["map_version"] or len(layout["grid_revision"]) != 64:
        raise ValueError("map_version and the qualified /map grid_revision are required")
    return layout


class RobotSearch:
    def __init__(self, telemetry, layout, config_dir, baseline):
        from trace_autonomy.observation_visibility import assess_visibility
        from trace_autonomy.perception import detect_blocks

        self.assess = assess_visibility
        self.detect = detect_blocks
        self.telemetry = telemetry
        self.baseline = baseline
        self.map_version = layout["map_version"]
        self.grid_revision = layout["grid_revision"]
        self.session_id = layout["session_id"]
        self.calibrations = {}
        self.regions = []
        self.session = self.active_session()
        self.envelope = float(layout["envelope_m"])
        if not 0 < self.envelope <= 4:
            raise ValueError("envelope_m must be within (0, 4]")
        implementation = hashlib.sha256(Path(assess_visibility.__code__.co_filename).read_bytes()).hexdigest()
        for region in layout["regions"]:
            def load_view(spec):
                point = read_json(config_dir / spec["point_record"])
                config_path = config_dir / spec["visibility_config"]
                config = read_json(config_path)
                viewpoint = tuple(point["pose"])
                if (point["map_id"] != self.map_version or point["session_id"] != self.session_id
                        or point["frame"] != "map" or point.get("navigation_verified") is not True
                        or point.get("arrival_view_verified") is not True):
                    raise ValueError(f"{point['id']} awaits qualified arrival on this map and session")
                if (config["map_id"] != self.map_version or config["implementation_sha256"] != implementation
                        or len(viewpoint) != 3 or not all(math.isfinite(v) for v in viewpoint)):
                    raise ValueError(f"{point['id']} calibrated view mismatch")
                base = config_path.parent
                reference = cv2.imread(str(base / config["reference_rgb"]))
                with np.load(base / config["reference_geometry"]) as geometry:
                    depth = geometry["depth_median"]
                    mask = geometry["stable_valid_depth_mask"]
                if reference is None or point["id"] in self.calibrations:
                    raise ValueError(f"{point['id']} reference unavailable or duplicate observation point")
                self.calibrations[point["id"]] = (config, reference, depth, mask)
                return View(point["id"], region["id"], viewpoint)

            primary = load_view(region["main"])
            backup = load_view(region["backup"]) if region.get("backup") else None
            self.regions.append(Region(region["id"], primary, backup))
        if not self.regions or len({region.id for region in self.regions}) != len(self.regions):
            raise ValueError("search needs at least one uniquely identified region")

    def active_session(self):
        return Path((self.baseline / "active_session.txt").read_text().strip())

    def check_binding(self):
        if self.active_session() != self.session:
            return "活动 ROS 会话已切换"
        meta = read_json(self.session / "manifest.json")
        if (meta.get("session_id"), meta.get("map_id")) != (self.session_id, self.map_version):
            return "观察点与当前会话地图不匹配"
        state = self.telemetry.snapshot()
        if not state["map"] or state["map"]["revision"] != self.grid_revision:
            return "实时栅格与已验收地图不匹配"
        if not state["pose"]:
            return "等待有效定位"
        return None

    def readiness(self):
        try:
            reason = self.check_binding()
            if reason:
                return reason
            state = self.telemetry.snapshot()
            if not state["camera"]["live"] or not state["gate"] or state["gate"]["armed"]:
                return "等待相机、停车状态与车端连接"
            meta = read_json(self.session / "manifest.json")
            region = read_json(Path("/home/ubuntu/ros2_ws/src/trace/autonomy_region.json"))
            if (meta.get("boundary_binding_verified") is not True or region.get("confirmed") is not True
                    or region.get("motion_permitted") is not True
                    or region.get("session_id") != self.session_id):
                return "等待本次现场活动边界验收"
            checks = sorted(self.session.glob("static_check_*.json"))
            check = read_json(checks[-1]) if checks else {}
            if (not check.get("passed") or check.get("seconds", 0) < 60
                    or not 0 <= time.time() - check.get("finished_at", 0) < 180
                    or (check.get("session_id"), check.get("map_id")) != (self.session_id, self.map_version)):
                return "等待本会话的静止检查通过"
        except (OSError, ValueError, KeyError):
            return "等待有效的会话验收记录"
        return None

    def navigate(self, view, task_id, cancel, deadline):
        reason = self.binding_status()
        if reason or cancel.is_set() or deadline <= time.monotonic():
            return dict(passed=False, reason=reason or "search_interrupted")
        if not self.epoch_matches():
            return dict(passed=False, reason="hardware_or_odometry_epoch_changed")
        label = "web_" + task_id + "_" + hashlib.sha256(view.id.encode()).hexdigest()[:8]
        remaining = deadline - time.monotonic()
        if remaining <= 0 or cancel.is_set():
            return dict(passed=False, reason="search_interrupted")
        with tempfile.TemporaryDirectory(prefix="trace-navigate-") as directory:
            cancel_file = Path(directory) / "cancel"
            command = [
                "bash", str(self.baseline.parents[1] / "nav_baseline_1115" / "run_nav.sh"),
                "--label", label, "--target", *(str(v) for v in view.pose),
                "--timeout", str(min(120, remaining)), "--envelope", str(self.envelope),
                "--cancel-file", str(cancel_file), "--expected-session", self.session_id,
                "--expected-map", self.map_version,
            ]
            if read_json(self.session / "manifest.json").get("fixed_local_map_anchor"):
                command.append("--local-scan-anchor")
            process = subprocess.Popen(command, start_new_session=True)
            abort_reason = None
            try:
                while process.poll() is None:
                    if not abort_reason:
                        abort_reason = self.binding_status()
                        if cancel.is_set() or time.monotonic() >= deadline:
                            abort_reason = "search_interrupted"
                        if abort_reason:
                            cancel_file.touch()
                    time.sleep(0.12)
            finally:
                if process.poll() is None:
                    cancel_file.touch()
                    process.wait()
        result_path = next(self.session.glob("goal_*_" + label + "/result.json"), None)
        if not result_path:
            return dict(passed=False, reason=abort_reason or "navigation_result_missing")
        result = read_json(result_path)
        return dict(passed=not abort_reason and result["passed"] and result.get("parked_zero_motors_verified"),
                    reason=abort_reason or result.get("error") or "",
                    result_path=str(result_path), final_pose=result.get("settled_pose", result.get("final_pose")),
                    action_status=result.get("action_status"))

    def epoch_matches(self):
        import baseline
        anchor = read_json(self.session / "site_anchor_current.json")
        odometry = anchor["odometry_process_identity"]
        try:
            ticks = Path(f"/proc/{int(odometry['pid'])}/stat").read_text().rsplit(")", 1)[-1].split()[19]
            if ticks != odometry["start_ticks"] or anchor["session_id"] != self.session_id:
                return False
            hardware_pid = int(anchor["hardware_pid"])
            remote = baseline.remote_python(
                "import pathlib; "
                "print(pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip()); "
                f"print(pathlib.Path('/proc/{hardware_pid}/stat').read_text().rsplit(')', 1)[-1].split()[19])",
                timeout=5,
            ).strip().splitlines()
            return remote == [anchor["robot_boot_id"], anchor["hardware_start_ticks"]]
        except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired):
            return False

    def binding_status(self):
        try:
            return self.check_binding()
        except (OSError, ValueError):
            return "当前导航会话不可读取"

    def capture(self, view, target, cancel, deadline):
        config, ref, ref_depth, mask = self.calibrations[view.id]
        last = self.telemetry.now()
        end = min(deadline, time.monotonic() + 10)
        consecutive = 0
        state = UNKNOWN
        reason = "no_fresh_synchronized_rgbd"
        while not cancel.is_set() and time.monotonic() < end:
            live = self.telemetry.snapshot()
            if self.binding_status() or not live["gate"] or live["gate"]["armed"]:
                return Observation(UNKNOWN, reason="parked_localization_unavailable")
            sample = self.telemetry.rgbd_since(last)
            if sample is None:
                cancel.wait(0.05)
                continue
            last = sample.stamp
            detections = self.detect(sample.color, sample.depth, sample.info, sample.camera_tf)
            result = self.assess(sample.color, sample.depth, detections, ref, ref_depth, mask, config,
                                 map_id=self.map_version, pose=sample.pose, image_age=sample.age,
                                 rgb_depth_skew=sample.skew, target=target)
            new_state, reason = result["state"], result["reason"]
            consecutive = consecutive + 1 if state == new_state else 1
            state = new_state
            if consecutive >= 3:
                ok, jpeg = cv2.imencode(".jpg", sample.color)
                if ok:
                    return Observation(state, sample.stamp, jpeg.tobytes(), sample.pose, reason)
                return Observation(UNKNOWN, reason="evidence_encoding_failed")
        return Observation(UNKNOWN, reason=reason)
