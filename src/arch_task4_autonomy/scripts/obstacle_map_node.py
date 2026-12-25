#!/usr/bin/env python3
"""Rocks and sticks seen by the LiDAR, remembered in a grid that Nav2 uses as its static layer.

Rocks as low as 7 cm disappear below the LiDAR's field of view when the rover gets close, so a
plain obstacle layer would lose them. Here every scan votes per 5 cm cell:
  * the ground height under every cell is a small plane fitted to the cells around it, without those
    that stick out of it. It follows gentle hills, so they do not count as rocks, and errors in the
    height and pitch of the pose estimate do not matter
  * if at least 30 % of the returns in a cell are above the ground, it gets a vote; the share keeps
    single noisy ground returns out. A scan that sees only ground there takes half a vote away
  * a cell is an obstacle from 3 votes on, until the votes are gone again, if a cell next to it is one too
From the map given to the teams (no rocks, no craters) come only the walls, and the BCZ, which
the rover must not drive over.

/obstacle_map (nav_msgs/OccupancyGrid, frame map)
"""
from collections import deque

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from task4_common import FRONT, HALF_WIDTH, REAR, load_map

# Boxes around the rover's body and its two wheel rows, in base_footprint, with 3 cm to spare.
# Returns whose ray passes through one of them are the rover itself or a mix of its edge and
# the ground behind it, which looks like an obstacle floating next to the rover.
ROVER_BOXES = [((-0.60, -0.54, 0.0), (0.27, 0.54, 0.545)),
               ((-0.60, 0.28, 0.0), (0.60, 0.54, 0.545)),
               ((-0.60, -0.54, 0.0), (0.60, -0.28, 0.545))]
RES = 0.05
MARGIN = 0.5            # grid cells outside the walls (m)
GROUND_SIGMA = 0.20     # size of the neighbourhood of a ground plane (m): smaller than a hill, larger than a rock


class ObstacleMap(Node):
    def __init__(self):
        super().__init__("obstacle_map_node")
        p = lambda name, default: self.declare_parameter(name, default).value
        arena = load_map(p("arena_map", ""))
        self.min_height = p("min_height", 0.045)    # above the local ground (m)
        self.max_height = p("max_height", 1.0)
        self.max_range = p("max_range", 3.5)
        self.wall_skip = p("wall_skip", 0.15)       # returns this close to a wall belong to the wall
        self.size = arena["arena"]["length"], arena["arena"]["width"]
        nx, ny = (int(round((s + 2 * MARGIN) / RES)) for s in self.size)
        x = (np.arange(nx) + 0.5) * RES - MARGIN
        y = (np.arange(ny) + 0.5) * RES - MARGIN
        X, Y = np.meshgrid(x, y)
        b = arena["zones"]["bcz"]
        self.known = ((X < 0) | (X > self.size[0]) | (Y < 0) | (Y > self.size[1]) |
                      ((X > b[0]) & (X < b[2]) & (Y > b[1]) & (Y < b[3])))
        self.X, self.Y = X, Y
        self.votes = np.zeros((ny, nx))
        self.solid = np.zeros((ny, nx), bool)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.clouds = deque(maxlen=5)
        self.create_subscription(PointCloud2, "/cloud_registered_body", self.on_cloud, 5)
        self.pub = self.create_publisher(OccupancyGrid, "/obstacle_map",
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.25, self.publish)

    def on_cloud(self, msg):
        self.clouds.append(msg)
        while self.clouds:
            m = self.clouds[0]
            try:
                t = self.buffer.lookup_transform("map", m.header.frame_id, Time.from_msg(m.header.stamp))
                b = self.buffer.lookup_transform("map", "base_footprint", Time.from_msg(m.header.stamp))
            except TransformException:
                return                              # the pose of this scan is still on its way
            self.clouds.popleft()
            self.update(m, matrix(t.transform), matrix(b.transform))

    def update(self, msg, T, B):
        raw = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
        o = [f.offset for f in msg.fields if f.name in "xyz"]
        p = np.stack([raw[:, k:k + 4].copy().view("<f4")[:, 0] for k in o], 1).astype(float)
        p = p @ T[:3, :3].T + T[:3, 3]
        rel = p - B[:3, 3]
        r = np.hypot(rel[:, 0], rel[:, 1])
        body = rel @ B[:3, :3]
        self_hit = ((body[:, 0] < FRONT + 0.05) & (body[:, 0] > REAR - 0.05) &
                    (np.abs(body[:, 1]) < HALF_WIDTH + 0.05))
        lens = (T[:3, 3] - B[:3, 3]) @ B[:3, :3]
        for box in ROVER_BOXES:
            self_hit |= ray_hits(lens, body, *box)
        w = self.wall_skip
        keep = ((r < self.max_range) & ~self_hit & (p[:, 0] > w) & (p[:, 0] < self.size[0] - w) &
                (p[:, 1] > w) & (p[:, 1] < self.size[1] - w))
        p, body = p[keep], body[keep]
        near = np.abs(body[:, 2]) < 1.2
        p, z = p[near], body[near, 2]
        i = ((p[:, 1] + MARGIN) / RES).astype(int), ((p[:, 0] + MARGIN) / RES).astype(int)
        n = self.votes.size
        cell = i[0] * self.votes.shape[1] + i[1]
        ground = self.ground(cell, z, n)
        if ground is None:
            return
        h = z - ground.ravel()[cell]                # NaN where the ground is unknown: neither hit nor low
        count = lambda which: np.bincount(cell[which], minlength=n).reshape(self.votes.shape)
        above = count((h > self.min_height) & (h < self.max_height))
        total = count(h < self.max_height)
        hit = (above > 0) & (above >= 0.3 * total)
        low = (total > 0) & ~hit
        self.votes += np.where(hit, 1.0, np.where(low, -0.5, 0.0))
        np.clip(self.votes, 0, 10, out=self.votes)
        self.solid = (self.votes >= 3) | (self.solid & (self.votes > 0))

    def obstacles(self):
        """Confirmed cells that touch another one. A rock fills several cells, noise only one.

        At the edge of the blind zone some cells are hit only by returns that noise has moved closer
        and higher. Their ground is never seen, so nothing would ever vote such a cell away again."""
        neighbours = cv2.filter2D(self.solid.astype(np.uint8), -1, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT)
        return self.solid & (neighbours >= 2)

    def ground(self, cell, z, n):
        """Ground height (above the plane under the wheels) for every cell, NaN where unknown."""
        shape = self.votes.shape
        points = np.bincount(cell, minlength=n)
        # the mean, not the height return: that one is pulled down by the range noise
        height = (np.bincount(cell, z, n) / np.maximum(points, 1)).reshape(shape)
        use = (points.reshape(shape) > 0) & (np.abs(height) < 0.35)
        if use.sum() < 60:
            return None
        blur = lambda a: cv2.GaussianBlur(a.astype(np.float64), (0, 0), GROUND_SIGMA / RES)
        X, Y = self.X, self.Y
        surface = None
        # weighted least squares around every cell at once; cells above the surface are rocks and drop out
        for above in (0.08, 0.05, 0.035, 0.03):
            w = use.astype(float)
            W = blur(w)
            m = W > 0.03
            Wm = np.where(m, W, 1.0)
            mean = lambda a: blur(w * a) / Wm
            mx, my, mz = mean(X), mean(Y), mean(height)
            # the small constant keeps the slope at zero where only a strip of ground is visible
            xx, yy = mean(X * X) - mx * mx + 0.004, mean(Y * Y) - my * my + 0.004
            xy = mean(X * Y) - mx * my
            xz, yz = mean(X * height) - mx * mz, mean(Y * height) - my * mz
            det = xx * yy - xy * xy
            sx, sy = (yy * xz - xy * yz) / det, (xx * yz - xy * xz) / det
            surface = np.where(m, mz + sx * (X - mx) + sy * (Y - my), np.nan)
            with np.errstate(invalid="ignore"):
                use &= height - surface < above
        return surface

    def publish(self):
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = RES
        msg.info.height, msg.info.width = self.votes.shape
        msg.info.origin.position.x = msg.info.origin.position.y = -MARGIN
        msg.info.origin.orientation.w = 1.0
        msg.data = np.where(self.known | self.obstacles(), 100, 0).astype(np.int8).ravel().tolist()
        self.pub.publish(msg)


def ray_hits(start, ends, low, high):
    """Which of the segments start -> ends pass through an axis-aligned box."""
    d = ends - start
    d = np.where(np.abs(d) < 1e-9, 1e-9, d)
    a, b = (np.array(low) - start) / d, (np.array(high) - start) / d
    enter, leave = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
    return (enter < leave) & (leave > 0) & (enter < 1)


def matrix(t):
    q, v = t.rotation, t.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = v.x, v.y, v.z
    return T


def main():
    rclpy.init()
    try:
        rclpy.spin(ObstacleMap())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy._rclpy_pybind11.RCLError:     # Ctrl-C while waiting
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()
