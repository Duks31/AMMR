"""Sim only: hold an object in the gripper once the jaws have closed on it.

Gazebo friction alone cannot hold an object reliably in these jaws, so the held
object is fixed to the gripper with a DetachableJoint (plugins in cika.gazebo).
To keep it honest, an object is attached only while the jaws are closing from
open, the object's centre lies between the jaws, and the jaws are touching it:
  * the jaws pushed the object (it moved more than touch_distance since they
    started closing). Gazebo's friction cannot hold an object in a V of closing
    jaws: they squeeze it out like a pip, so the first push is the grip; or
  * the jaws stopped on it.
It is fixed where it is, so nothing jumps.

Gazebo 6.18 ignores <initial_attach>false</initial_attach> and welds every
object to the gripper when the robot loads, so this node detaches them all as
soon as the robot appears. Start it together with Gazebo. When the jaws stop, the node also
commands them to hold that angle, so they don't close through the object once
it is attached. When the jaws open again the object is released and falls.

Inputs:  /joint_states (left jaw angle), /sim/dynamic_poses (Gazebo poses),
         TF base_footprint -> gripper_mount_1.
Outputs: /cika/grasp/<model>/attach|detach, /gripper_controller/joint_trajectory
         (hold), /sim/held_object (name, or "" when empty).
"""

import math
from collections import deque

import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JAW = "left_gripper_1_joint"
GRIPPER_LINK = "gripper_mount_1"
ROBOT_MODEL = "cika"
ROBOT_BASE = "base_footprint"


def quat_to_mat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class GraspAttacher(Node):
    def __init__(self):
        super().__init__("sim_grasp_attacher")
        self.objects = self.declare_parameter("objects", [
            "waste_can_1", "waste_can_2", "waste_can_3",
            "waste_carton_1", "waste_carton_2", "waste_nonrecyclable_1",
        ]).value
        # Region between the jaws, in the gripper_mount_1 frame (m).
        self.zone_x = self.declare_parameter("zone_x", [0.09, 0.19]).value
        self.zone_yz = self.declare_parameter("zone_half_width", 0.05).value
        self.closing_below = self.declare_parameter("closing_below", 1.0).value  # rad
        self.touch_distance = self.declare_parameter("touch_distance", 0.003).value  # m
        # Jaws shut tighter than this hold nothing: an object touching them then is
        # under or beside them, not between them (real grips are 0.18 to 1.2 rad).
        self.min_grip = self.declare_parameter("min_grip_angle", 0.1).value  # rad

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.poses = {}  # Gazebo model name -> (position, rotation matrix) in world
        self.jaw_hist = deque(maxlen=100)  # (sim time s, jaw angle), one per 10 ms: 1 s
        self.held = None
        self.held_at = None  # jaw angle when attached
        self.release_at = None  # jaw angle above which the held object is let go
        self.was_open = False
        self.open_level = None  # jaw angle once the jaws have settled open
        self.closing_from = None  # object positions when the jaws began closing
        self.startup_detaches = 0  # detach-all messages sent after the robot appears

        self.attach_pub = {o: self.create_publisher(Empty, f"/cika/grasp/{o}/attach", 1)
                           for o in self.objects}
        self.detach_pub = {o: self.create_publisher(Empty, f"/cika/grasp/{o}/detach", 1)
                           for o in self.objects}
        self.hold_pub = self.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 1)
        self.held_pub = self.create_publisher(String, "/sim/held_object", 1)

        self.create_subscription(TFMessage, "/sim/dynamic_poses", self.on_poses, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.create_timer(0.05, self.step)
        self.create_timer(1.0, lambda: self.held_pub.publish(String(data=self.held or "")))

    def on_poses(self, msg):
        for t in msg.transforms:
            if t.child_frame_id in self.objects or t.child_frame_id == ROBOT_MODEL:
                p, q = t.transform.translation, t.transform.rotation
                self.poses[t.child_frame_id] = (np.array([p.x, p.y, p.z]),
                                                quat_to_mat((q.x, q.y, q.z, q.w)))

    def on_joints(self, msg):
        if JAW in msg.name:
            now = self.get_clock().now().nanoseconds * 1e-9
            # /joint_states comes at several hundred Hz: keep one sample per 10 ms.
            if not self.jaw_hist or now - self.jaw_hist[-1][0] >= 0.01:
                self.jaw_hist.append((now, msg.position[msg.name.index(JAW)]))

    def jaw_stopped(self):
        """True if the jaw moved less than 0.01 rad over the last 0.3 s of sim time."""
        if len(self.jaw_hist) < 2 or self.jaw_hist[-1][0] - self.jaw_hist[0][0] < 0.3:
            return False
        recent = [a for t, a in self.jaw_hist if t >= self.jaw_hist[-1][0] - 0.3]
        return max(recent) - min(recent) < 0.01

    def object_between_jaws(self):
        """Name of the object whose centre is between the jaws, or None."""
        if ROBOT_MODEL not in self.poses:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(ROBOT_BASE, GRIPPER_LINK, Time(),
                                                 timeout=Duration(seconds=0.02))
        except Exception:
            return None
        g_p = tf.transform.translation
        g_q = tf.transform.rotation
        r_p, r_m = self.poses[ROBOT_MODEL]  # robot model frame == base_footprint
        grip_p = r_p + r_m @ np.array([g_p.x, g_p.y, g_p.z])
        grip_m = r_m @ quat_to_mat((g_q.x, g_q.y, g_q.z, g_q.w))
        best, best_d = None, math.inf
        for name in self.objects:
            if name not in self.poses:
                continue
            local = grip_m.T @ (self.poses[name][0] - grip_p)
            if (self.zone_x[0] <= local[0] <= self.zone_x[1]
                    and abs(local[1]) <= self.zone_yz and abs(local[2]) <= self.zone_yz):
                d = abs(local[1]) + abs(local[2])
                if d < best_d:
                    best, best_d = name, d
        return best

    def hold_jaw(self, angle):
        traj = JointTrajectory()
        traj.joint_names = [JAW]
        point = JointTrajectoryPoint()
        point.positions = [angle]
        point.time_from_start = Duration(seconds=0.1).to_msg()
        traj.points = [point]
        self.hold_pub.publish(traj)

    def step(self):
        if self.startup_detaches < 20 and ROBOT_MODEL in self.poses:
            # Repeat for 1 s so it lands even if the bridge connects late.
            for name in self.objects:
                self.detach_pub[name].publish(Empty())
            self.startup_detaches += 1
            if self.startup_detaches == 20:
                self.get_logger().info("Released all objects welded to the gripper at load")
        if not self.jaw_hist:
            return
        jaw = self.jaw_hist[-1][1]
        if jaw > self.closing_below + 0.1 and self.closing_from is None:
            self.was_open = True
            if self.jaw_stopped():
                self.open_level = jaw

        if self.held is None and self.was_open:
            # Closing = 0.05 rad below where the jaws settled open (an opening
            # overshoot settling back must not count).
            if (self.closing_from is None and self.open_level is not None
                    and jaw < self.open_level - 0.05):
                self.closing_from = {n: p.copy() for n, (p, _) in self.poses.items()}
            if self.closing_from is None:
                return
            # Stalled short of open: on a wide object (the carton) the jaws stop at
            # about 1.05 rad, so a fixed "closed" angle would miss that grip.
            stopped = jaw < self.open_level - 0.1 and self.jaw_stopped()
            name = self.object_between_jaws()
            pushed = name in self.closing_from and np.linalg.norm(
                self.poses[name][0] - self.closing_from[name]) > self.touch_distance
            if name and (pushed or stopped) and jaw >= self.min_grip:
                self.hold_jaw(jaw)
                self.attach_pub[name].publish(Empty())
                self.held, self.held_at = name, jaw
                # Let go once the jaws have opened half way back to where they were
                # open (at most 0.25 rad): a wide object is gripped close to fully
                # open, and the jaws never open 0.25 rad past that.
                self.release_at = jaw + max(0.03, min(0.25, (self.open_level - jaw) / 2))
                how = "jaws pushed it" if pushed else "jaws stopped on it"
                self.get_logger().info(f"Gripped {name} (jaw {jaw:.2f} rad, {how})")
            if self.held or stopped:  # gripped, or shut on nothing
                self.was_open, self.open_level, self.closing_from = False, None, None
        elif self.held is not None and jaw > self.release_at:
            # Jaws opening: let go.
            self.detach_pub[self.held].publish(Empty())
            self.get_logger().info(f"Released {self.held}")
            self.held = None


def main():
    rclpy.init()
    node = GraspAttacher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
