"""Step a private Gazebo Harmonic server with the prototype's force-driven wheels."""

import ctypes
import math
import os
import subprocess
import time
from collections import deque
from contextlib import contextmanager
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
GZ = ROOT / "gz-models"
WORLD = "/world/payload_aircraft"
SIDES = ("left", "right")


def build_drive(folder):
    components = ROOT / "payload_controller/components"
    util = components / "util"
    path = folder / "drive.so"
    subprocess.run(
        [
            "g++",
            "-std=c++17",
            "-O2",
            "-fPIC",
            "-shared",
            "-I",
            components / "payload",
            "-I",
            components / "drivers/motor",
            "-I",
            util,
            HERE / "drive.cpp",
            ROOT / "ros_ws/src/sae/payload/parking_api.cpp",
            components / "payload/parking.cpp",
            components / "payload/routes.cpp",
            components / "payload/capture.cpp",
            util / "pid.cpp",
            util / "feedforward.cpp",
            util / "pwmcontroller.cpp",
            "-o",
            path,
        ],
        check=True,
    )
    library = ctypes.CDLL(str(path))
    drive = library.step_drive
    drive.argtypes = [ctypes.c_int64, *([ctypes.c_double] * 7), ctypes.POINTER(ctypes.c_double)]
    drive.restype = None
    return library


def write_world(
    folder,
    survey,
    center,
    yaw,
    *,
    camera_hz=10,
    camera_hfov=1.74,
    image_width=1280,
    image_height=960,
    camera_yaw=0,
    camera_pitch=0,
    camera_roll=0,
    camera_z=0.05,
    rear_mu=0.05,
):
    tree = ET.parse(GZ / "worlds/payload_aircraft.sdf")
    world = tree.find("world")
    world.find("physics/real_time_factor").text = "0"
    world.find("include/pose").text = f"{center[0]} {center[1]} 0 0 0 {yaw}"
    for key, value in zip(("latitude_deg", "longitude_deg"), survey.origin):
        world.find("spherical_coordinates/" + key).text = str(value)
    # The original ground supplies friction. The measured perimeter is paint, not a wall.
    model = ET.SubElement(world, "model", name="surveyed_dlz")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="perimeter")
    for i, b in enumerate(survey.corners):
        a = survey.corners[i - 1]
        x, y = (a + b) / 2
        angle = math.atan2(*(b - a)[::-1])
        visual = ET.SubElement(link, "visual", name=f"side_{i}")
        ET.SubElement(visual, "pose").text = f"{x} {y} 0.001 0 0 {angle}"
        box = ET.SubElement(ET.SubElement(visual, "geometry"), "box")
        ET.SubElement(box, "size").text = f"{np.linalg.norm(b - a)} 0.025 0.001"
        material = ET.SubElement(visual, "material")
        for part in ("ambient", "diffuse"):
            ET.SubElement(material, part).text = "0.07 0.25 0.55 1"
    tree.write(folder / "parking.sdf")
    rover = ET.parse(GZ / "models/payload_pwm/model.urdf")
    rover.find(".//joint[@name='camera_joint']/origin").set("xyz", f"0.058 0 {camera_z}")
    for side in SIDES:
        contact = rover.find(f".//gazebo[@reference='rear_{side}_wheel']")
        for key in ("mu1", "mu2"):
            contact.find(key).text = str(rear_mu)
    sensor = rover.find(".//sensor[@name='camera']")
    sensor.find("update_rate").text = str(camera_hz)
    sensor.find("camera/horizontal_fov").text = str(camera_hfov)
    sensor.find("camera/image/width").text = str(image_width)
    sensor.find("camera/image/height").text = str(image_height)
    sensor.find("pose").text = f"0 0 0 {camera_roll} {-camera_pitch} {camera_yaw}"
    rover.write(folder / "rover.urdf")
    cfg = (GZ / "server.config").read_text()
    (folder / "server.config").write_text(
        "\n".join(line for line in cfg.splitlines() if "OpticalFlowSystem" not in line)
    )


def stamp(msg):
    t = msg.header.stamp
    return t.sec * 10**9 + t.nsec


def wait(condition, detail, timeout_s=12):
    deadline = time.monotonic() + timeout_s
    while not condition():
        if time.monotonic() > deadline:
            raise TimeoutError(detail())
        time.sleep(0.003)


class Gazebo:
    def __init__(
        self,
        folder,
        xy,
        yaw,
        library,
        peer_pose=None,
        *,
        name="payload_0",
        camera_hz=10,
        phase_ms=0,
    ):
        from gz.msgs10.camera_info_pb2 import CameraInfo
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.imu_pb2 import IMU
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.world_control_pb2 import WorldControl
        from gz.transport13 import Node

        self.name = name
        self.camera_hz = camera_hz
        self.images = deque(maxlen=8)
        model = WORLD + "/model/" + name
        camera = model + "/link/camera_link/sensor/camera"
        self.peer = None
        self.ticks = None
        self.drive = library.step_drive
        self.node = Node()
        self.sensors = {}
        self.gyro = []
        self.truth = []
        self.torque = [
            self.node.advertise(f"/model/{name}/joint/front_{s}_wheel_joint/cmd_force", Double)
            for s in SIDES
        ]
        self.node.subscribe(Model, model + "/joint_state", lambda m: self.sensors.update(joint=m))
        self.node.subscribe(
            CameraInfo, camera + "/camera_info", lambda m: self.sensors.update(info=m)
        )
        self.node.subscribe(Image, camera + "/image", self.receive_image)
        self.node.subscribe(
            IMU,
            model + "/link/base_link/sensor/imu_sensor/imu",
            lambda m: self.gyro.append((stamp(m), m.angular_velocity.z)),
        )
        self.node.subscribe(Pose_V, WORLD + "/dynamic_pose/info", self.score_pose)
        spawn = EntityFactory(name=name, sdf_filename=str(folder / "rover.urdf"))
        spawn.pose.position.x, spawn.pose.position.y = xy
        spawn.pose.position.z = 0.025
        spawn.pose.orientation.z = math.sin(yaw / 2)
        spawn.pose.orientation.w = math.cos(yaw / 2)
        self.request("/create", spawn)
        if name != "payload_0":
            return
        if peer_pose is not None:
            self.peer = Gazebo(folder, *peer_pose, library, name="payload_1", camera_hz=camera_hz)
        time.sleep(0.35)
        warmup_ms = (500 if camera_hz == 10 else 1000) + phase_ms
        self.request("/control", WorldControl(pause=True, multi_step=warmup_ms + 1))
        wait(
            lambda: (
                all(p.has_connections() for p in self.torque)
                and self.gyro
                and self.gyro[-1][0] >= (warmup_ms - 10) * 1000000
            ),
            lambda: "No wheel connection or IMU",
            timeout_s=35,
        )
        self.ns = warmup_ms * 1_000_000
        if self.peer:
            self.peer.ns = self.ns

    def receive_image(self, image):
        self.images.append(image)
        self.sensors["image"] = image

    def score_pose(self, msg):
        # Kept separately and read only by the scorer after sending the command.
        for pose in msg.pose:
            if pose.name == self.name:
                self.truth.append(
                    (
                        stamp(msg),
                        pose.position.x,
                        pose.position.y,
                        2 * math.atan2(pose.orientation.z, pose.orientation.w),
                    )
                )

    def request(self, service, msg):
        from gz.msgs10.boolean_pb2 import Boolean

        ok, reply = self.node.request(WORLD + service, msg, type(msg), Boolean, 10000)
        if not ok or not reply.data:
            raise RuntimeError("Gazebo request failed " + service)

    def read(self, ticks_per_turn):
        from gz.msgs10.world_control_pb2 import WorldControl

        self.ns += 100_000_000
        self.request("/control", WorldControl(pause=True, multi_step=100))
        # The camera runs independently of the 10 Hz drive. Wait only for
        # the last exposure due on this tick, never for a future image.
        due_ns = (self.ns * self.camera_hz // 10**9) * 10**9 // self.camera_hz
        # Joint states arrive every 50 ms. With an offset control clock,
        # the next encoder reading can still be in the future.
        joint_due_ns = self.ns - self.ns % 50_000_000
        wait(
            lambda: (
                "info" in self.sensors
                and "image" in self.sensors
                and stamp(self.sensors["image"]) >= due_ns - 5_000_000
                and "joint" in self.sensors
                and stamp(self.sensors["joint"]) >= joint_due_ns - 5_000_000
                and self.gyro[-1][0] >= self.ns - 5_000_000
            ),
            lambda: (
                f"Missing sample at {self.ns}, got {[(k, stamp(v)) for k, v in self.sensors.items()]} gyro {self.gyro[-1]}"
            ),
        )
        gyro = [z for ns, z in self.gyro[-30:] if self.ns - 100_000_000 < ns <= self.ns]
        if len(gyro) < 15:
            raise ValueError("Missing gyro data")
        joints = {j.name: j.axis1 for j in self.sensors["joint"].joint}
        wheels = [joints[f"front_{side}_wheel_joint"] for side in SIDES]
        counts = np.rint(np.array([j.position for j in wheels]) * ticks_per_turn / math.tau)
        if self.ticks is None:
            self.ticks = counts
        self.measured = (counts - self.ticks) * math.tau / ticks_per_turn / 0.1
        self.ticks = counts
        self.shaft = [j.velocity for j in wheels]
        return counts, float(np.mean(gyro)), self.sensors["image"], self.sensors["info"]

    def command(self, targets, sequence):
        from gz.msgs10.double_pb2 import Double

        output = (ctypes.c_double * 4)()
        self.drive(self.ns // 1000, *targets, sequence, *self.measured, *self.shaft, output)
        for pub, torque in zip(self.torque, output[2:]):
            if not pub.publish(Double(data=torque)):
                raise RuntimeError("Wheel publication failed")
        # Give both force subscribers time to receive before advancing the paused world.
        time.sleep(0.005)
        return output[:2]

    def close(self):
        from gz.msgs10.double_pb2 import Double

        if self.peer:
            self.peer.close()
        for pub in self.torque:
            pub.publish(Double(data=0))
        for topic in self.node.subscribed_topics():
            self.node.unsubscribe(topic)


@contextmanager
def server(
    folder,
    survey,
    center,
    xy,
    yaw,
    library,
    *,
    rover_yaw=None,
    peer_pose=None,
    camera_hz=10,
    phase_ms=0,
    camera_hfov=1.74,
    image_width=1280,
    image_height=960,
    camera_yaw=0,
    camera_pitch=0,
    camera_roll=0,
    camera_z=0.05,
    rear_mu=0.05,
):
    if not 1 <= camera_hz <= 30 or not 0 <= phase_ms < 100:
        raise ValueError("Use a 1–30 Hz camera and a drive offset below 100 ms")
    write_world(
        folder,
        survey,
        center,
        yaw,
        camera_hz=camera_hz,
        camera_hfov=camera_hfov,
        image_width=image_width,
        image_height=image_height,
        camera_yaw=camera_yaw,
        camera_pitch=camera_pitch,
        camera_roll=camera_roll,
        camera_z=camera_z,
        rear_mu=rear_mu,
    )
    os.environ["GZ_PARTITION"] = f"parking_{os.getpid()}"
    env = os.environ.copy()
    env["GZ_SIM_RESOURCE_PATH"] = str(GZ / "models") + ":" + env.get("GZ_SIM_RESOURCE_PATH", "")
    env["GZ_SIM_SERVER_CONFIG_PATH"] = str(folder / "server.config")
    with (folder / "server.log").open("w") as log:
        proc = subprocess.Popen(
            ["gz", "sim", "-s", "--headless-rendering", folder / "parking.sdf"],
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            sim = Gazebo(
                folder,
                xy,
                yaw if rover_yaw is None else rover_yaw,
                library,
                peer_pose,
                camera_hz=camera_hz,
                phase_ms=phase_ms,
            )
            try:
                yield sim
            finally:
                sim.close()
        except Exception:
            print((folder / "server.log").read_text()[-1200:])
            raise
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
