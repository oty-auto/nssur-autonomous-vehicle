"""Run the archived Python follower and its C++ port in an isolated ROS 2 graph."""

from collections import deque
import json
import math
import os
from pathlib import Path as FilePath
import subprocess
import sys
import tempfile
import time
from zipfile import ZipFile

from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String
import yaml


TOPICS = {
    "valid": Bool,
    "steering_deg": Float32,
    "solution": String,
    "control_snapshot": String,
    "steering_diagnostics": String,
    "steering_model_status": String,
    "guideline_fusion": String,
}
LANGUAGES = ("python", "cpp")
NAMESPACE = "/nssur_port_test"


def output_topic(language, topic):
    return f"{NAMESPACE}/{language}/{topic}"


def launch_args(language, parameters):
    args = ["--ros-args", "--params-file", str(parameters),
            "-r", f"__node:={language}_intersection_path_follower"]
    for topic in TOPICS:
        args.extend(["-r", f"/planning/intersection/{topic}:={output_topic(language, topic)}"])
    for name, value in {
        "path_topic": NAMESPACE + "/path",
        "terminal_segment_topic": NAMESPACE + "/terminal",
        "guideline_topic": NAMESPACE + "/guide",
    }.items():
        args.extend(["-p", f"{name}:={value}"])
    return args


def unpack_reference(archive, destination):
    files = ("scripts/intersection_path_follower_node.py", "scripts/path_steering_core.py",
             "config/autonomy_supervisor.yaml")
    with ZipFile(archive) as bundle:
        for filename in files:
            candidates = [path for path in bundle.namelist() if path == filename or path.endswith("/" + filename)]
            if len(candidates) != 1:
                raise ValueError(f"Expected one original {filename}")
            (destination / FilePath(filename).name).write_bytes(bundle.read(candidates[0]))
    return destination / FilePath(files[0]).name


def compare(label, left, right):
    if type(left) is not type(right):
        raise AssertionError(f"{label}: {left!r} vs {right!r} have different types")
    if isinstance(left, dict) and left.keys() == right.keys():
        for key in left:
            compare(f"{label}.{key}", left[key], right[key])
    elif isinstance(left, list) and len(left) == len(right):
        for index, (first, second) in enumerate(zip(left, right)):
            compare(f"{label}[{index}]", first, second)
    elif isinstance(left, float) and math.isclose(left, right, abs_tol=1e-8, rel_tol=1e-8):
        return
    elif left != right:
        raise AssertionError(f"{label}: Python {left!r}, C++ {right!r}")


class Probe(Node):
    def __init__(self, processes, frame, guide_enabled):
        super().__init__("nssur_cpp_port_probe")
        self.processes = processes
        self.frame = frame
        self.guide_enabled = guide_enabled
        self.samples = {}
        self.inputs = {
            "path": self.create_publisher(Path, NAMESPACE + "/path", 10),
            "terminal": self.create_publisher(String, NAMESPACE + "/terminal", 10),
            "guide": self.create_publisher(String, NAMESPACE + "/guide", 10),
        }
        self.receivers = []
        for language in LANGUAGES:
            for topic, message_type in TOPICS.items():
                self.samples[language, topic] = deque(maxlen=80)
                self.receivers.append(self.create_subscription(
                    message_type, output_topic(language, topic), self.receiver(language, topic), 10
                ))

    def receiver(self, language, topic):
        def receive(message):
            payload = json.loads(message.data) if TOPICS[topic] is String else message.data
            self.samples[language, topic].append((time.monotonic(), payload))
        return receive

    def until(self, predicate, label, seconds=8):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for name, process in self.processes.items():
                if process.poll() is not None:
                    raise RuntimeError(f"{name} exited with status {process.returncode}")
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return
        raise AssertionError(f"Timed out waiting for {label}")

    def path_message(self, points, stamp=None, frame=None):
        path = Path()
        stamp = self.get_clock().now().nanoseconds if stamp is None else stamp
        seconds, nanoseconds = divmod(stamp, 1_000_000_000)
        path.header.stamp = Time(sec=seconds, nanosec=nanoseconds)
        path.header.frame_id = frame if frame is not None else self.frame
        for x, y in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        return path, stamp

    def check(self, label, stamp, after, *, valid, terminal=False, guide=False, target_y=None):
        matched = {}

        def received():
            matched.clear()
            for language in LANGUAGES:
                for topic, message_type in TOPICS.items():
                    candidates = reversed(self.samples[language, topic])
                    for recorded, payload in candidates:
                        if recorded < after:
                            break
                        target = payload
                        if topic == "control_snapshot":
                            target = payload["solution"]
                        if message_type is String:
                            if target["path_stamp_ns"] != stamp:
                                continue
                            if "valid" in target and target["valid"] != valid:
                                continue
                        if topic == "steering_diagnostics" and payload["terminal_target_active"] != terminal:
                            continue
                        if target_y is not None and topic == "steering_diagnostics" and not math.isclose(
                            payload["target_y_m"], target_y, abs_tol=1e-8
                        ):
                            continue
                        if topic == "guideline_fusion" and payload["used"] != guide:
                            continue
                        if topic == "valid" and payload != valid:
                            continue
                        matched[language, topic] = payload
                        break
            if len(matched) != len(LANGUAGES) * len(TOPICS):
                return False
            return all(
                matched[lang, "control_snapshot"]["solution"] == matched[lang, "solution"]
                and matched[lang, "control_snapshot"]["target"] == matched[lang, "steering_diagnostics"]
                for lang in LANGUAGES
            )

        self.until(received, label)
        for language in LANGUAGES:
            solution = matched[language, "solution"]
            measured_angle = matched[language, "steering_deg"]
            if not math.isclose(measured_angle, solution["steering_deg"], abs_tol=1e-5, rel_tol=1e-7):
                self.until(
                    lambda: math.isclose(self.samples[language, "steering_deg"][-1][1],
                                         solution["steering_deg"], abs_tol=1e-5, rel_tol=1e-7),
                    f"{label}: {language} angle topic", seconds=0.45
                )
                matched[language, "steering_deg"] = self.samples[language, "steering_deg"][-1][1]
        for topic in TOPICS:
            compare(f"{label}: {topic}", matched["python", topic], matched["cpp", topic])
        print(f"PASS {label}: {len(TOPICS)} topics matched", flush=True)

    def drive_scenarios(self):
        self.until(lambda: all(pub.get_subscription_count() >= 2 for pub in self.inputs.values())
                   and all(self.count_publishers(output_topic(lang, topic)) >= 1
                           for lang in LANGUAGES for topic in TOPICS), "ROS discovery", seconds=25)
        straight = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (4.0, 0.0), (6.0, 0.0)]
        curve = [(0.5 * i, 0.02 * i * i) for i in range(18)]
        for label, points in (("straight path", straight), ("curve lookahead and gain", curve)):
            path, stamp = self.path_message(points)
            after = time.monotonic()
            self.inputs["path"].publish(path)
            self.check(label, stamp, after, valid=True)
        self.check("stale path revokes steering", stamp, time.monotonic(), valid=False)
        path, stamp = self.path_message(straight)
        after = time.monotonic()
        self.inputs["path"].publish(path)
        self.check("fresh path after timeout", stamp, after, valid=True)
        after = time.monotonic()
        self.inputs["path"].publish(path)
        self.check("duplicate source stamp revoked", 0, after, valid=False)

        path, stamp = self.path_message([(1, 0.2), (2, 0.7)])
        metadata = {"version": 1, "path_stamp_ns": stamp, "frame_id": self.frame,
                    "terminal_approach": True, "endpoint_x_m": 2.0, "endpoint_y_m": 0.7}
        after = time.monotonic()
        self.inputs["terminal"].publish(String(data=json.dumps(metadata)))
        self.inputs["path"].publish(path)
        self.check("matching terminal metadata", stamp, after, valid=True, terminal=True)

        if self.guide_enabled:
            self.drive_guide_scenarios(straight)

        path, _ = self.path_message(straight, frame="wrong_frame")
        after = time.monotonic()
        self.inputs["path"].publish(path)
        self.check("unexpected frame revoked", 0, after, valid=False)

    def drive_guide_scenarios(self, straight):
        path, stamp = self.path_message(straight)
        correction = {"version": 1, "mode": "shadow", "status": "SELECTED",
                      "selection_valid": True, "lateral_correction_m": 0.2,
                      "image_stamp_ns": stamp, "route_stamp_ns": stamp,
                      "vehicle_command_authorized": False}
        after = time.monotonic()
        self.inputs["guide"].publish(String(data=json.dumps(correction)))
        self.inputs["path"].publish(path)
        self.check("matched guide correction", stamp, after, valid=True, guide=True, target_y=0.07)
        after = time.monotonic()
        self.inputs["guide"].publish(String(data=json.dumps(correction)[:-1] + ', "version": 1}'))
        self.check("duplicate JSON key revokes correction", stamp, after, valid=True, target_y=0.0)


def run_graph(reference, parameters, profile):
    parameters.write_text(yaml.safe_dump({"/**": {"ros__parameters": profile}}))
    processes = {}
    try:
        processes["python"] = subprocess.Popen([
            sys.executable, str(reference), *launch_args("python", parameters)
        ])
        binary = (FilePath(get_package_prefix("nssur_cpp_follower")) /
                  "lib" / "nssur_cpp_follower" / "intersection_path_follower")
        processes["cpp"] = subprocess.Popen([str(binary), *launch_args("cpp", parameters)])
        rclpy.init(args=[])
        probe = Probe(processes, profile["base_frame"], profile["guideline_fusion_enabled"])
        try:
            probe.drive_scenarios()
        finally:
            probe.destroy_node()
            rclpy.shutdown()
    finally:
        for process in processes.values():
            if process.poll() is None:
                process.terminate()
        for process in processes.values():
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def main():
    if len(sys.argv) != 2:
        raise SystemExit("Usage: check_ros_topics.py ARCHIVED_SOURCE_ZIP")
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = str(100 + os.getpid() % 30)
    with tempfile.TemporaryDirectory(prefix="nssur-ros-topic-check-") as directory:
        temporary = FilePath(directory)
        reference = unpack_reference(sys.argv[1], temporary)
        archive_config = yaml.safe_load((temporary / "autonomy_supervisor.yaml").read_text())
        profile = archive_config["intersection_path_follower"]["ros__parameters"]
        print("Archived vehicle profile", flush=True)
        run_graph(reference, temporary / "profile.yaml", profile)
        print("Guide correction profile", flush=True)
        guide_profile = {**profile, "base_frame": "base_link", "guideline_fusion_enabled": True,
                         "guideline_timeout_sec": 0.8, "path_timeout_sec": 1.3}
        run_graph(reference, temporary / "profile.yaml", guide_profile)


if __name__ == "__main__":
    main()
