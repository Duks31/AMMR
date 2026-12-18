"""Sim only: stand-in for the OAK-D waste detector (cika_perception inference_node).

Publishes the same WasteDetectionArray, on the same topic and in the same frame
(oak_rgb_camera_optical_frame), but from Gazebo's ground truth instead of YOLO,
so the task manager can't tell the difference. It reports only what the real
camera could see:
  * the object's centre projects inside the 640x480 image (hfov 1.2043 rad),
  * it is between min_range and max_range from the camera,
  * it is on the floor (not held by the gripper or sitting in a bin).
Positions get Gaussian noise of noise_per_metre x distance on each axis, and a
bounding box is projected from the object's size. Objects hiding each other are
not modelled.

Labels follow the real model's two classes: cans -> plastic, cartons -> paper.
Anything else (waste_nonrecyclable_*) is never reported.

Inputs:  /sim/dynamic_poses (Gazebo poses), TF base_footprint -> camera.
Output:  /cika/perception/waste_detections
"""

import math

import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

from cika_perception.msg import WasteDetection, WasteDetectionArray

from cika_bringup.sim_grasp_attacher import quat_to_mat

ROBOT_MODEL = "cika"
ROBOT_BASE = "base_footprint"  # the robot model's Gazebo pose is this frame's

# Gazebo model name prefix -> (label, radius or half-width m, height m)
KINDS = {
    "waste_can_": ("plastic", 0.033, 0.122),
    "waste_carton_": ("paper", 0.033, 0.11),
}


class SimWasteDetector(Node):
    def __init__(self):
        super().__init__("sim_waste_detector")
        p = self.declare_parameter
        self.frame = p("camera_frame", "oak_rgb_camera_optical_frame").value
        self.width = p("image_width", 640).value
        self.height = p("image_height", 480).value
        hfov = p("hfov", 1.2043).value
        self.min_range = p("min_range", 0.3).value  # m
        self.max_range = p("max_range", 4.5).value  # m
        self.max_z = p("max_object_z", 0.2).value  # m, centre higher than this = not on the floor
        self.noise = p("noise_per_metre", 0.01).value  # m of noise per m of distance
        self.f = (self.width / 2) / math.tan(hfov / 2)  # focal length, px

        self.poses = {}  # model name -> (position, rotation) in the Gazebo world
        self.cam = None  # (rotation, translation): base_footprint -> camera optical frame
        self.rng = np.random.default_rng()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(
            WasteDetectionArray, p("detections_topic", "/cika/perception/waste_detections").value, 10)
        self.create_subscription(TFMessage, "/sim/dynamic_poses", self.on_poses, 10)
        self.create_timer(1.0 / p("rate", 10.0).value, self.step)

    def on_poses(self, msg):
        for t in msg.transforms:
            name = t.child_frame_id
            if name == ROBOT_MODEL or any(name.startswith(k) for k in KINDS):
                tr, q = t.transform.translation, t.transform.rotation
                self.poses[name] = (np.array([tr.x, tr.y, tr.z]), quat_to_mat((q.x, q.y, q.z, q.w)))

    def camera_transform(self):
        if self.cam is None:  # the camera is fixed on the robot: look it up once
            try:
                t = self.tf_buffer.lookup_transform(self.frame, ROBOT_BASE, Time(),
                                                    timeout=Duration(seconds=0.05)).transform
            except Exception:
                return None
            q, tr = t.rotation, t.translation
            self.cam = (quat_to_mat((q.x, q.y, q.z, q.w)), np.array([tr.x, tr.y, tr.z]))
        return self.cam

    def project(self, c):
        """Pixel (u, v) of a point in the optical frame (x right, y down, z forward)."""
        return self.width / 2 + self.f * c[0] / c[2], self.height / 2 + self.f * c[1] / c[2]

    def step(self):
        cam = self.camera_transform()
        if cam is None or ROBOT_MODEL not in self.poses:
            return
        r_pos, r_rot = self.poses[ROBOT_MODEL]
        c_rot, c_tr = cam

        out = WasteDetectionArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame
        for name, (pos, _) in self.poses.items():
            kind = next((k for k in KINDS if name.startswith(k)), None)
            if kind is None or pos[2] > self.max_z:
                continue
            label, radius, height = KINDS[kind]
            in_base = r_rot.T @ (pos - r_pos)
            c = c_rot @ in_base + c_tr
            dist = float(np.linalg.norm(c))
            if c[2] <= 0 or not self.min_range <= dist <= self.max_range:
                continue
            u, v = self.project(c)
            if not (0 <= u < self.width and 0 <= v < self.height):
                continue

            # Box from the object's silhouette: top and bottom centres, +-radius sideways.
            up = c_rot @ np.array([0.0, 0.0, height / 2])
            corners = [self.project(c + s * up + np.array([dx, 0.0, 0.0]))
                       for s in (-1, 1) for dx in (-radius, radius)]
            us, vs = [k[0] for k in corners], [k[1] for k in corners]

            noisy = c + self.rng.normal(0.0, self.noise * dist, 3)
            det = WasteDetection()
            det.label = label
            det.confidence = float(np.clip(0.95 - 0.05 * dist, 0.6, 0.95))
            det.bbox = [float(max(0, min(us))), float(max(0, min(vs))),
                        float(min(self.width - 1, max(us))), float(min(self.height - 1, max(vs)))]
            det.position.x, det.position.y, det.position.z = (float(x) for x in noisy)
            det.has_3d_position = True
            out.detections.append(det)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = SimWasteDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
