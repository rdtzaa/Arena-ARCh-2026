"""One headless simulation of a layout: launch file, rover state, cameras, tag detection."""
import math
import os
import re
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
from ros_gz_interfaces.msg import Contacts
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image

from drive_waypoints import WaypointDriver
from measure_arena import pose_matrix

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORKSPACE = os.path.dirname(os.path.dirname(PKG))


def sourced(command):
    """Shell command line that runs with the workspace environment."""
    return ["bash", "-c", "source '%s/install/setup.bash' && exec %s" % (WORKSPACE, command)]


def isolated_env(index):
    """Environment that keeps a simulation apart from others on this machine and network."""
    return dict(os.environ, ROS_DOMAIN_ID=str(20 + (os.getpid() + index) % 80), ROS_LOCALHOST_ONLY="1",
                GZ_PARTITION="arena_%d_%d" % (os.getpid(), index), GZ_IP="127.0.0.1",
                # gz.msgs10 cannot be imported with a newer pip protobuf otherwise
                PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION="python")


def rover_sdf(camera_height):
    """The rover as Gazebo sees it (xacro -> URDF -> SDF)."""
    urdf = os.path.join("/tmp", "arena_%s.urdf" % uuid.uuid4().hex)
    try:
        subprocess.run(sourced("xacro '%s/urdf/rover_with_camera.urdf.xacro' camera_height:=%g -o %s" % (
            PKG, camera_height, urdf)), check=True)
        out = subprocess.run(["gz", "sdf", "-p", urdf], check=True, capture_output=True, text=True).stdout
    finally:
        if os.path.exists(urdf):
            os.remove(urdf)
    return ET.fromstring(out[out.index("<sdf"):]).find("model")


def rover_footprint(model):
    """Corners of the rectangle around all collision shapes, in base_footprint."""
    joints = {j.findtext("child"): pose_matrix(j) for j in model.findall("joint")}
    lo, hi = np.full(2, np.inf), np.full(2, -np.inf)
    for link in model.findall("link"):
        T = joints.get(link.get("name"), np.eye(4)) @ pose_matrix(link)
        for c in link.findall("collision"):
            M = T @ pose_matrix(c)
            box, cyl = c.find("geometry/box"), c.find("geometry/cylinder")
            if box is not None:
                e = np.abs(M[:3, :3]) @ (np.array(box.findtext("size").split(), float) / 2)
            else:
                r, h = float(cyl.findtext("radius")), float(cyl.findtext("length")) / 2
                axis = M[:3, 2]
                e = h * np.abs(axis) + r * np.sqrt(np.clip(1 - axis ** 2, 0, None))
            lo, hi = np.minimum(lo, M[:2, 3] - e[:2]), np.maximum(hi, M[:2, 3] + e[:2])
    return np.array([(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])])


# ---------------------------------------------------------------- cameras
class Camera:
    """Pinhole camera with the pose of a Gazebo camera link (x forward, z up)."""

    def __init__(self, T, hfov, width, height):
        self.T, self.hfov, self.size = T, hfov, (width, height)
        self.f = width / 2 / math.tan(hfov / 2)
        self.K = np.array([[self.f, 0, width / 2], [0, self.f, height / 2], [0, 0, 1]])

    @classmethod
    def at(cls, x, y, z, roll, pitch, yaw, hfov, width, height):
        e = ET.fromstring("<e><pose>%r %r %r %r %r %r</pose></e>" % tuple(float(v) for v in (x, y, z, roll, pitch, yaw)))
        return cls(pose_matrix(e), hfov, width, height)

    def project(self, p):
        """World points -> (pixels, depth)."""
        d = (np.atleast_2d(p) - self.T[:3, 3]) @ self.T[:3, :3]
        depth = np.where(np.abs(d[:, 0]) < 1e-9, 1e-9, d[:, 0])
        return np.stack([self.size[0] / 2 - self.f * d[:, 1] / depth,
                         self.size[1] / 2 - self.f * d[:, 2] / depth], 1), d[:, 0]

    def from_optical(self, t):
        """Point in the optical frame (x right, y down, z forward) -> world."""
        return self.T[:3, :3] @ np.array([t[2], -t[0], -t[1]]) + self.T[:3, 3]


def detect(image, camera, tags, tag_size):
    """AprilTags in an RGB image, each compared with the tag table.

    Returns {id: dict(...)}; an id that is not in the table, or is seen twice, has known=False.
    """
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_RGB2GRAY))
    ids = [] if ids is None else [int(i) for i in ids.ravel()]
    s = tag_size / 2
    square = np.array([(-s, s, 0), (s, s, 0), (s, -s, 0), (-s, -s, 0)])
    out = {}
    for i, c in zip(ids, corners):
        c = c.reshape(4, 2)
        centre = c.mean(0)
        found = dict(known=i in tags and i not in out, side=float(np.linalg.norm(c - np.roll(c, 1, 0), axis=1).mean()))
        if i in tags:
            t = np.array([tags[i][k] for k in "xyz"])
            pixel, _ = camera.project(t)
            _, _, tvec = cv2.solvePnP(square, c.astype(float), camera.K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            found.update(pixel_error=float(np.linalg.norm(pixel[0] - centre)),
                         distance=float(np.linalg.norm(t - camera.T[:3, 3])),
                         position_error=float(np.linalg.norm(camera.from_optical(tvec.ravel()) - t)),
                         # OpenCV's first corner is the lower right one of an upright AprilTag
                         upright=bool((c[0] > centre).all()))
        out[i] = found
    return out


# ---------------------------------------------------------------- simulation
class Session:
    """Runs the launch file of this package headless and records what the rover does.

    Must be used in a process whose environment came from isolated_env().
    """

    def __init__(self, layout, camera_height, log):
        self.layout, self.camera_height = layout, camera_height
        self.track, self.contacts, self.image, self.info = [], [], None, None
        self.key = "ARENA_SESSION=%s" % uuid.uuid4().hex
        self.log = open(log, "w")
        self.process = subprocess.Popen(
            sourced("ros2 launch arch_excavation_arena excavation_arena.launch.py layout:=%s gui:=false "
                    "camera_height:=%g" % (layout, camera_height)),
            stdout=self.log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True,
            env=dict(os.environ, ARENA_SESSION=self.key.split("=")[1]))
        rclpy.init()
        self.node = WaypointDriver()
        self.node.create_subscription(Odometry, "/odom", self._on_odom, 50)
        self.node.create_subscription(Contacts, "/arena/contacts", self._on_contacts, 50)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.node.send()
        self.node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(self.process.pid, signal.SIGINT)
            self.process.wait(8)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass
        for pid in filter(str.isdigit, os.listdir("/proc")):    # only processes of this session
            try:
                if self.key.encode() in open("/proc/%s/environ" % pid, "rb").read().split(b"\0"):
                    os.kill(int(pid), signal.SIGKILL)
            except (OSError, PermissionError):
                pass
        self.log.close()

    def _on_odom(self, msg):
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.track.append((t.sec + t.nanosec * 1e-9, p.x, p.y, p.z, roll, pitch, yaw))

    def _on_contacts(self, msg):
        names = {n.name for c in msg.contacts for n in (c.collision1, c.collision2)}
        solid = {n.split("::")[-1] for n in names if "::obstacles::" in n}
        others = {n.split("::")[-2] for n in names if "::obstacles::" not in n}
        self.contacts.append((self.track[-1][0] if self.track else 0.0, solid, others))

    def wait(self, condition, timeout):
        """Process messages until condition() is true; timeout in wall-clock seconds."""
        end = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > end or self.process.poll() is not None:
                return False
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return True

    def run(self, seconds):
        """Let the simulation continue for some simulated seconds."""
        if not self.track:
            return False
        t = self.track[-1][0] + seconds
        return self.wait(lambda: self.track[-1][0] >= t, 10 + 10 * seconds)

    def array(self, since=0.0):
        return np.array([p for p in self.track if p[0] >= since])

    def camera_image(self, timeout=30):
        """(RGB image, Camera) from the rover's own camera, through the ROS bridge."""
        self.image = self.info = None
        subs = [self.node.create_subscription(Image, "/camera/image_raw", lambda m: setattr(self, "image", m), 2),
                self.node.create_subscription(CameraInfo, "/camera/camera_info", lambda m: setattr(self, "info", m), 2)]
        ok = self.wait(lambda: self.image is not None and self.info is not None, timeout)
        if ok:                          # the first frame can predate the last textures
            self.image, t = None, self.track[-1][0]
            ok = self.wait(lambda: self.image is not None and self.image.header.stamp.sec +
                           self.image.header.stamp.nanosec * 1e-9 > t, timeout)
        for s in subs:
            self.node.destroy_subscription(s)
        if not ok:
            return None, None
        m = self.image
        rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :3 * m.width].reshape(m.height, m.width, 3)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pose = min(self.track, key=lambda p: abs(p[0] - t))
        base = Camera.at(*pose[1:4], *pose[4:7], 1, 1, 1).T
        lens = np.eye(4)
        lens[:3, 3] = self.lens
        hfov = 2 * math.atan(m.width / 2 / self.info.k[0])
        return rgb, Camera(base @ lens, hfov, m.width, m.height)

    def remove_rover(self):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_pb2 import Entity
        from gz.transport13 import Node

        request = Entity()
        request.name, request.type = "rover", Entity.MODEL
        ok, reply = Node().request("/world/%s/remove" % self.layout, request, Entity, Boolean, 5000)
        if not (ok and reply.data):
            raise RuntimeError("could not remove the rover")

    def survey(self, cameras, camera_xml=None, timeout=60):
        """Images from temporary static cameras, {name: Camera} -> {name: RGB image}."""
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.image_pb2 import Image as GzImage
        from gz.transport13 import Node

        links = ""
        for name, c in cameras.items():
            xml = camera_xml or ("<camera><horizontal_fov>%f</horizontal_fov><image><width>%d</width><height>%d"
                                 "</height><format>R8G8B8</format></image><clip><near>0.05</near><far>60</far>"
                                 "</clip></camera>" % (c.hfov, *c.size))
            r = c.T[:3, :3]
            rpy = (math.atan2(r[2, 1], r[2, 2]), math.asin(-r[2, 0]), math.atan2(r[1, 0], r[0, 0]))
            links += ("<link name='{n}'><pose>{p}</pose><sensor name='{n}' type='camera'><topic>survey/{n}</topic>"
                      "<update_rate>4</update_rate>{x}</sensor></link>").format(
                          n=name, p=" ".join("%.6f" % v for v in (*c.T[:3, 3], *rpy)), x=xml)
        request = EntityFactory()
        request.sdf = "<sdf version='1.9'><model name='survey'><static>true</static>%s</model></sdf>" % links
        gz = Node()
        ok, reply = gz.request("/world/%s/create" % self.layout, request, EntityFactory, Boolean, 5000)
        if not (ok and reply.data):
            raise RuntimeError("could not create the survey cameras")
        frames = {name: [] for name in cameras}

        def subscribe(name):
            def store(m):
                if len(frames[name]) < 3:           # the first frame can predate the last textures
                    frames[name].append((m.width, m.height, m.data))
            gz.subscribe(GzImage, "/survey/" + name, store)

        for name in cameras:
            subscribe(name)
        self.wait(lambda: all(len(f) >= 3 for f in frames.values()), timeout)
        for name in cameras:
            gz.unsubscribe("/survey/" + name)
        return {n: np.frombuffer(f[-1][2], np.uint8).reshape(f[-1][1], f[-1][0], 3) for n, f in frames.items() if f}

    def use_rover_model(self, model):
        """Read the lens position and the camera settings from the rover's SDF."""
        sensor = next(s for s in model.iter("sensor") if s.get("type") == "camera")
        self.lens = pose_matrix(sensor)[:3, 3]
        self.camera_xml = re.sub(r">\s+<", "><", ET.tostring(sensor.find("camera"), encoding="unicode"))
        c = sensor.find("camera")
        self.intrinsics = (float(c.findtext("horizontal_fov")), int(c.findtext("image/width")),
                           int(c.findtext("image/height")))
