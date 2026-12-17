#!/usr/bin/env python3
"""
task_manager_node.py
────────────────────────────────────────────────────────────────────────────
Orchestrates Cika's waste-collection loop.

    IDLE ⇄ EXPLORING
      └─detection─▶ NAVIGATING ─▶ ALIGNING ─▶ REFINING ─▶ APPROACHING ─▶ PICKING ─▶ IDLE
    (both bins full, or the whole map looked at) ─▶ RETURNING ─▶ FINISHED

EXPLORING    With no target for explore_wait, drive to the spot the explorer
             (explorer.py) picks: the one from which the most floor the camera
             hasn't looked at lately, or the most unmapped edge, is in view.
             There turn a full circle to look around, then pick the next spot.
             A detection on the way stops the robot; it then looks again
             standing still (IDLE), since one glimpse on the move may be a
             blur, and resumes exploring if the waste isn't confirmed.
IDLE         Wait for a detection on /cika/perception/waste_detections. Of the
             confident plastic/paper detections, take the nearest. Its position
             is transformed from the camera frame into the odom frame (TF at the
             image's timestamp; see local_frame) and stored: from here on the
             robot works from that stored point, not from the camera, because
             the level camera loses sight of the object before the robot is
             close enough to pick it.
NAVIGATING   Nav2 drives to a standoff point standoff_distance short of the
             object, facing it. The approach direction is the one nearest to
             straight from the robot along which the robot's footprint stays
             clear of obstacles in the global costmap all the way in to the
             pick point (waste next to a wall or a rack is approached from
             its open side). Detections are ignored while moving: camera
             latency smears them.
ALIGNING     Nav2 stops within 25 cm / 29 deg of that pose, so turn to face the
             object and drive or back up to standoff_distance. There the object
             sits well inside the image: the level camera loses an object on the
             floor at about 0.95 m.
REFINING     Stand still, let settle_time pass, then take the median of the
             detections over refine_time. This close, standing still, the
             position is accurate to a centimetre or two.
             If the object isn't seen, give up on it rather than grab blind.
APPROACHING  Turn to face it and drive straight until it is pick_distance ahead
             of base_footprint. Nav2's goal tolerance is too coarse for the arm.
             ALIGNING and APPROACHING use Nav2's spin / drive_on_heading / backup
             behaviours, which check the costmap for collisions.
PICKING      The stored point is transformed into base_link from wherever the
             robot actually stopped, then the arm runs (task_server):
                 3 + xyz : pick
                 1 | 2   : drop into bin 1 (plastic) or bin 2 (paper)
                 4       : rest

RETURNING    With finish_when_done, the mission ends when both bins hold
             bin_capacity items or the explorer has looked at the whole map once
             (no revisits). The robot drives back to where it started.
FINISHED     Parked; logs how many items went into each bin. A bin that is full
             earlier just stops that label being picked.

A target that fails (Nav2, approach or pick) is ignored around where it was last
seen for blacklist_time, so the robot doesn't retry the same spot forever; the arm is sent to rest after a
failed pick. Labels other than plastic/paper are never picked. After every arm
sequence the costmaps are cleared: the depth camera marked the picked object from
afar, and up close it is below the camera's view, so that mark would never clear
and would block the next move.
"""

import math
from enum import Enum, auto
from statistics import median

import numpy as np

import rclpy
import tf2_ros
import tf2_geometry_msgs  # noqa: F401 — registers PointStamped/PoseStamped transforms
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from cika_perception.msg import WasteDetectionArray
from cika_manipulator.action import RobotarmTask
from cika_task_manager_core.explorer import Explorer

# task_server task numbers
TASK_PICK = 3
TASK_REST = 4
TASK_DROP = {"plastic": 1, "paper": 2}  # label → bin


class State(Enum):
    IDLE = auto()
    EXPLORING = auto()
    NAVIGATING = auto()
    ALIGNING = auto()
    REFINING = auto()
    APPROACHING = auto()
    PICKING = auto()
    RETURNING = auto()  # mission over, driving back to the start
    FINISHED = auto()


class Target:
    def __init__(self, label: str, p: Point, frame: str):
        self.label = label
        self.p = p
        self.frame = frame  # local_frame (odom)


class TaskManagerNode(Node):

    def __init__(self):
        super().__init__("task_manager_node")

        p = self.declare_parameter
        self.conf_thresh = p("conf_threshold", 0.55).value
        self.global_frame = p("global_frame", "map").value
        self.base_frame = p("base_frame", "base_footprint").value  # Nav2 robot_base_frame
        self.arm_frame = p("arm_frame", "base_link").value  # task_server goal frame
        # Frame the target is kept in. Not the map: while SLAM (or AMCL) corrects the
        # robot's pose, a point stored in the map moves by up to ~0.5 m relative to
        # the world. Odom (wheels + IMU) is continuous and drifts only a few cm over
        # the trip to the object. The map is used only for the Nav2 goal (converted
        # when sent) and for remembering failed spots.
        self.local_frame = p("local_frame", "odom").value
        self.max_range = p("max_target_range", 4.5).value  # m, ignore detections further away
        self.max_obj_height = p("max_object_height", 0.30).value  # m, above that it isn't on the floor
        self.match_radius = p("match_radius", 0.40).value  # m, same object if this close
        self.standoff = p("standoff_distance", 1.3).value  # m, Nav2 stops this far from the object
        self.nav_retries_max = p("nav2_retry_limit", 1).value
        self.standoff_tol = p("standoff_tolerance", 0.10).value  # m
        self.refine_time = p("refine_time", 1.5).value  # s
        self.settle_time = p("settle_time", 0.5).value  # s, ignore detections this soon after stopping
        self.align_yaw_tol = p("align_yaw_tolerance", 0.15).value  # rad, just enough to have it in view
        self.pick_dist = p("pick_distance", 0.50).value  # m, object ahead of base_frame to pick
        # Stop with the object this far left of centre: the turntable's range starts
        # at straight ahead, so an object even slightly right costs it a full turn.
        self.lateral = p("pick_lateral_offset", 0.04).value  # m
        self.dist_tol = p("distance_tolerance", 0.03).value  # m
        self.yaw_tol = p("yaw_tolerance", 0.05).value  # rad
        self.approach_speed = p("approach_speed", 0.10).value  # m/s
        self.approach_steps_max = p("max_approach_steps", 4).value
        # Window in which a pick is still worth trying if an approach move fails.
        self.reach_x = p("reach_x", [0.40, 0.60]).value  # m, ahead of base_frame
        self.reach_y = p("reach_half_width", 0.15).value  # m
        self.blacklist_radius = p("blacklist_radius", 0.30).value  # m
        self.blacklist_time = p("blacklist_time", 120.0).value  # s
        # Robot footprint, base_frame: x from back to front, and half width (m).
        self.fp_x = p("footprint_x", [-0.33, 0.30]).value
        self.fp_half_width = p("footprint_half_width", 0.34).value
        self.approach_step_deg = p("approach_angle_step", 15.0).value  # deg, directions tried
        self.object_radius = p("object_clear_radius", 0.20).value  # m, the object's own costmap mark
        self._costmap = None
        # Mission end: stop picking a label once its bin holds bin_capacity items;
        # finish when both bins are full or the whole map has been looked at once,
        # then drive back to where the robot started.
        self.bin_capacity = p("bin_capacity", 3).value
        self.finish_when_done = p("finish_when_done", True).value
        self._in_bin = {label: 0 for label in TASK_DROP}
        self._gave_up = 0
        self._home = None  # (x, y, yaw) in global_frame when the mission started
        self._started_at = None
        self._explore_rounds = 0
        self.explore = p("explore", True).value
        self.explore_wait = p("explore_wait", 3.0).value  # s with no target before exploring
        self.explorer = Explorer(
            cell=p("explore_cell", 1.0).value,
            view_range=p("explore_view_range", 3.5).value,
            view_min=p("explore_view_min", 0.9).value,
            hfov=p("camera_hfov", 1.2).value,
            revisit_time=p("explore_revisit_time", 300.0).value,
            clearance=p("explore_clearance", 0.8).value,
            robot_radius=p("explore_robot_radius", 0.45).value,
            dist_weight=p("explore_dist_weight", 1.0).value,
            min_gain=p("explore_min_gain", 4).value,
            fail_time=self.blacklist_time)

        self._state = State.IDLE
        self._target: Target | None = None
        self._run = 0  # bumped on every reset; callbacks from older runs are ignored
        self._goal_handle = None
        self._timer = None
        self._nav_retries = 0
        self._approach_steps = 0
        self._creep = False  # final approach at half speed after a "collision ahead" stop
        self._samples: list[Point] = []
        self._refine_from = 0.0  # s, detections stamped earlier are ignored
        self._arm_seq: list[tuple] = []
        self._arm_idx = 0
        self._picked_ok = False
        self._ready = False  # Nav2 and arm action servers seen
        self._blacklist: list[tuple[float, float, float]] = []  # (x, y, expiry s), in the map
        self._seen_at: Point | None = None  # target's last detection, in the map
        self._idle_until = 0.0  # s, explore after this if still IDLE
        self._accept_from = 0.0  # s, IDLE ignores detections stamped earlier
        self._explore_goal = None

        self.tf_buffer = tf2_ros.Buffer()
        # Own thread: TF must keep arriving while a callback here waits for a
        # transform at a detection's timestamp (Humble's default is spin_thread=False,
        # and then every such wait times out on a blocked executor).
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)

        self._nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._spin = ActionClient(self, Spin, "spin")
        self._drive = ActionClient(self, DriveOnHeading, "drive_on_heading")
        self._backup = ActionClient(self, BackUp, "backup")
        self._arm = ActionClient(self, RobotarmTask, "task_server")
        self._clear = [self.create_client(ClearEntireCostmap, srv) for srv in (
            "local_costmap/clear_entirely_local_costmap",
            "global_costmap/clear_entirely_global_costmap")]

        self.create_subscription(
            WasteDetectionArray,
            p("detections_topic", "/cika/perception/waste_detections").value,
            self._detections_cb, 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, p("map_topic", "/map").value,
                                 self.explorer.set_map, latched)
        self.create_timer(0.5, self._tick)
        self.create_subscription(OccupancyGrid, p("costmap_topic", "/global_costmap/costmap").value,
                                 self._costmap_cb, latched)

        self._state_pub = self.create_publisher(String, "/cika/task_state", 10)
        self.create_timer(1.0, lambda: self._state_pub.publish(String(data=self._state.name)))

        self.get_logger().info("Task manager ready | IDLE, looking for waste")

    # ── Helpers ───────────────────────────────────────────────────────────────
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_state(self, s: State):
        self._state = s
        self._state_pub.publish(String(data=s.name))

    def _to_frame(self, ps: PointStamped, frame: str) -> Point | None:
        """Transform at the message's stamp; if that isn't available, at the latest."""
        try:
            return self.tf_buffer.transform(ps, frame, timeout=Duration(seconds=0.1)).point
        except Exception:
            pass
        try:
            latest = PointStamped(point=ps.point)
            latest.header.frame_id = ps.header.frame_id  # stamp 0 = latest
            return self.tf_buffer.transform(latest, frame, timeout=Duration(seconds=0.1)).point
        except Exception as exc:
            self.get_logger().warn(f"TF {ps.header.frame_id} → {frame} failed: {exc}",
                                   throttle_duration_sec=5.0)
            return None

    def _robot_pose(self, frame: str):
        """(x, y, yaw) of base_frame in `frame`, or None."""
        try:
            t = self.tf_buffer.lookup_transform(frame, self.base_frame, Time(),
                                                timeout=Duration(seconds=0.2)).transform
        except Exception as exc:
            self.get_logger().warn(f"No robot pose: {exc}", throttle_duration_sec=5.0)
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def _target_in(self, frame: str) -> Point | None:
        ps = PointStamped(point=self._target.p)
        ps.header.frame_id = self._target.frame
        return self._to_frame(ps, frame)

    def _blacklisted(self, p: Point) -> bool:
        now = self._now()
        self._blacklist = [b for b in self._blacklist if b[2] > now]
        return any(math.hypot(p.x - x, p.y - y) < self.blacklist_radius
                   for x, y, _ in self._blacklist)

    def _after(self, seconds: float, fn):
        """Call fn once after `seconds` (sim time when use_sim_time is set)."""
        self._cancel_timer()

        def fire():
            self._cancel_timer()
            fn()
        self._timer = self.create_timer(seconds, fire)

    def _cancel_timer(self):
        if self._timer is not None:
            self._timer.cancel()
            self.destroy_timer(self._timer)
            self._timer = None

    def _send(self, client: ActionClient, goal, on_result, what: str):
        """Send an action goal; on_result(succeeded: bool, result) is called once."""
        run = self._run
        if not client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(f"{what}: action server not available")
            on_result(False, None)
            return

        def on_response(fut):
            if run != self._run:
                return
            handle = fut.result()
            if not handle.accepted:
                self.get_logger().warn(f"{what}: goal rejected")
                on_result(False, None)
                return
            self._goal_handle = handle
            handle.get_result_async().add_done_callback(on_done)

        def on_done(fut):
            if run != self._run:
                return
            self._goal_handle = None
            res = fut.result()
            on_result(res.status == GoalStatus.STATUS_SUCCEEDED, res.result)

        client.send_goal_async(goal).add_done_callback(on_response)

    def _servers_ready(self) -> bool:
        if self._ready:
            return True
        missing = [n for n, c in (("navigate_to_pose", self._nav), ("spin", self._spin),
                                  ("drive_on_heading", self._drive), ("backup", self._backup),
                                  ("task_server", self._arm)) if not c.server_is_ready()]
        if not self.tf_buffer.can_transform(self.global_frame, self.base_frame, Time()):
            missing.append(f"the {self.global_frame} frame")  # SLAM / AMCL not up yet
        if missing:
            self.get_logger().info(f"Waiting for {', '.join(missing)}", throttle_duration_sec=10.0)
            return False
        self._ready = True
        self._idle_until = self._now() + self.explore_wait  # first look at what's in view
        self._home = self._robot_pose(self.global_frame)
        self._started_at = self._now()
        self.get_logger().info("Nav2 and the arm are up, looking for waste")
        return True

    # ── Detections ────────────────────────────────────────────────────────────
    def _detections_cb(self, msg: WasteDetectionArray):
        if self._state not in (State.IDLE, State.EXPLORING, State.REFINING):
            return  # busy with a target
        if not self._servers_ready():
            return
        robot = self._robot_pose(self.local_frame)
        if robot is None:
            return

        found = []  # (distance from robot, label, point in local_frame, point in global_frame)
        for d in msg.detections:
            if d.label not in TASK_DROP or not d.has_3d_position or d.confidence < self.conf_thresh:
                continue
            if self._in_bin[d.label] >= self.bin_capacity:
                continue  # its bin is full
            ps = PointStamped(header=msg.header, point=d.position)
            m = self._to_frame(ps, self.local_frame)
            if m is None or m.z > self.max_obj_height:  # held, or not on the floor
                continue
            dist = math.hypot(m.x - robot[0], m.y - robot[1])
            if dist > self.max_range:
                continue
            on_map = PointStamped(point=m)  # for the blacklist: latest transform is enough
            on_map.header.frame_id = self.local_frame
            g = self._to_frame(on_map, self.global_frame)
            if self._state != State.REFINING and g is not None and self._blacklisted(g):
                continue
            found.append((dist, d.label, m, g))
        if not found:
            return

        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self._state == State.EXPLORING:
            dist, label, _, _ = min(found, key=lambda f: f[0])
            self.get_logger().info(f"Spotted {label} {dist:.1f} m away, stopping to look")
            self._stop_exploring()
            self._accept_from = self._now() + self.settle_time
            self._idle_until = self._accept_from + 2.0  # not confirmed: explore on
            return

        if self._state == State.IDLE:
            if stamp < self._accept_from:
                return
            dist, label, m, g = min(found, key=lambda f: f[0])
            self._target = Target(label, m, self.local_frame)
            self._seen_at = g
            self.get_logger().info(
                f"Target: {label}, {dist:.2f} m away"
                + (f", at ({g.x:.2f}, {g.y:.2f}) on the map" if g else ""))
            self._navigate()
            return

        # Standing still at the standoff point: collect detections of the same object.
        same = [f for f in found if f[1] == self._target.label
                and math.hypot(f[2].x - self._target.p.x, f[2].y - self._target.p.y) < self.match_radius]
        if not same:
            return
        _, _, m, g = min(same, key=lambda f: math.hypot(f[2].x - self._target.p.x, f[2].y - self._target.p.y))
        if stamp >= self._refine_from:
            self._seen_at = g or self._seen_at
            self._samples.append(m)

    # ── EXPLORING ─────────────────────────────────────────────────────────────
    def _tick(self):
        pose = self._robot_pose(self.global_frame)
        if pose is None:
            return
        now = self._now()
        self.explorer.mark_seen(*pose, now)
        if (self.explore and self._state == State.IDLE and self._servers_ready()
                and now >= self._idle_until):  # ready first: it sets the first wait
            self._explore(pose, now)

    def _explore(self, pose, now):
        if self.explorer.map is None:
            self.get_logger().info("Exploring: waiting for the map", throttle_duration_sec=10.0)
            return
        goal = self.explorer.pick_goal(pose[0], pose[1], now, first_pass=self.finish_when_done)
        if goal is None:
            if (self.finish_when_done and self._explore_rounds > 0
                    and not self.explorer.any_failed(now)):
                self._finish("the whole map has been looked at")
                return
            self.get_logger().info("Nothing left to look at for now", throttle_duration_sec=60.0)
            self._idle_until = now + 10.0
            return
        self._explore_rounds += 1
        self._explore_goal = goal
        nav = NavigateToPose.Goal()
        nav.pose.header.frame_id = self.global_frame
        nav.pose.header.stamp = self.get_clock().now().to_msg()
        nav.pose.pose.position.x = goal.x
        nav.pose.pose.position.y = goal.y
        nav.pose.pose.orientation.z = math.sin(goal.yaw / 2)
        nav.pose.pose.orientation.w = math.cos(goal.yaw / 2)
        self._set_state(State.EXPLORING)
        self.get_logger().info(f"Exploring: going to ({goal.x:.1f}, {goal.y:.1f}), "
                               f"{goal.gain} m² of floor to look at from there")
        self._send(self._nav, nav, self._explore_nav_done, "Nav2 (explore)")

    def _explore_nav_done(self, ok, _):
        if not ok:
            self.get_logger().warn("Exploring: could not reach that spot, trying another")
            self.explorer.failed(self._explore_goal, self._now())
            self._clear_costmaps()  # in case a stale depth-camera mark was in the way
            self._explore_idle(1.0)
            return
        goal = Spin.Goal(target_yaw=2 * math.pi)  # look all around
        goal.time_allowance.sec = 40
        self._send(self._spin, goal, self._explore_spin_done, "spin (look around)")

    def _explore_spin_done(self, ok, _):
        if not ok:
            self.get_logger().warn("Exploring: look-around turn stopped early")
        self.explorer.visited(self._explore_goal, self._now())
        self._explore_idle(0.0)

    def _stop_exploring(self):
        self._run += 1  # drop the pending Nav2 / spin result
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        self._explore_goal = None
        self._set_state(State.IDLE)

    def _explore_idle(self, wait):
        self._explore_goal = None
        self._set_state(State.IDLE)
        self._idle_until = self._now() + wait

    # ── NAVIGATING ────────────────────────────────────────────────────────────
    def _costmap_cb(self, msg: OccupancyGrid):
        info = msg.info
        self._costmap = (np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width),
                         info.resolution, info.origin.position.x, info.origin.position.y,
                         msg.header.frame_id)

    def _approach_clear(self, ox, oy, a) -> bool:
        """Footprint free of lethal costmap cells at every pose of a straight run
        heading `a` from the standoff point to the pick point (costmap frame)."""
        grid, res, mx, my, _ = self._costmap
        pad = 0.05
        fx, fy = np.meshgrid(np.arange(self.fp_x[0] - pad, self.fp_x[1] + pad + 1e-6, res / 2),
                             np.arange(-self.fp_half_width - pad, self.fp_half_width + pad + 1e-6, res / 2))
        fx, fy = fx.ravel(), fy.ravel()
        c, s = math.cos(a), math.sin(a)
        for d in np.arange(self.pick_dist, self.standoff + 1e-6, 0.1):
            wx = ox - d * c + fx * c - fy * s
            wy = oy - d * s + fx * s + fy * c
            keep = np.hypot(wx - ox, wy - oy) > self.object_radius  # not the object itself
            col = ((wx[keep] - mx) / res).astype(int)
            row = ((wy[keep] - my) / res).astype(int)
            inside = (row >= 0) & (row < grid.shape[0]) & (col >= 0) & (col < grid.shape[1])
            if np.any(grid[row[inside], col[inside]] >= 100):  # lethal
                return False
        return True

    def _approach_heading(self, robot_frame_pose):
        """Heading (in the costmap frame) to approach the target along, or None.
        Tries straight from the robot first, then further and further round."""
        o = self._target_in(self._costmap[4])
        if o is None:
            return None
        base = math.atan2(o.y - robot_frame_pose[1], o.x - robot_frame_pose[0])
        step = math.radians(self.approach_step_deg)
        for k in range(int(round(math.pi / step)) + 1):
            for a in ((base,) if k == 0 else (base + k * step, base - k * step)):
                if self._approach_clear(o.x, o.y, a):
                    return a
        return None

    def _navigate(self):
        robot = self._robot_pose(self.local_frame)
        if robot is None:
            self._fail("no robot pose")
            return
        o = self._target.p
        dx, dy = o.x - robot[0], o.y - robot[1]
        dist = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx)  # approach heading in local_frame: straight from the robot
        turn = 0.0

        if self._costmap is not None:
            cm_robot = self._robot_pose(self._costmap[4])
            heading = self._approach_heading(cm_robot) if cm_robot else None
            if cm_robot and heading is None:
                self._fail("no clear way to drive straight up to it")
                return
            if heading is not None:  # costmap-frame heading → local_frame
                h = heading + robot[2] - cm_robot[2]
                turn = math.atan2(math.sin(h - yaw), math.cos(h - yaw))
                yaw += turn
                if abs(turn) > 0.05:
                    self.get_logger().info(f"Approaching from {math.degrees(turn):.0f} deg round, "
                                           "the direct way in is blocked")
        if dist <= self.standoff + 0.3 and abs(turn) < 0.05:
            self.get_logger().info(f"Already {dist:.2f} m from the target, skipping Nav2")
            self._align()
            return

        local = PoseStamped()
        local.header.frame_id = self.local_frame  # stamp 0: latest transform
        local.pose.position.x = o.x - self.standoff * math.cos(yaw)
        local.pose.position.y = o.y - self.standoff * math.sin(yaw)
        local.pose.orientation.z = math.sin(yaw / 2)
        local.pose.orientation.w = math.cos(yaw / 2)
        goal = NavigateToPose.Goal()
        try:  # Nav2 plans in the map: convert the goal now, with the current correction
            goal.pose = self.tf_buffer.transform(local, self.global_frame, timeout=Duration(seconds=0.5))
        except Exception as exc:
            self._fail(f"cannot transform the Nav2 goal into {self.global_frame}: {exc}")
            return
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        self._set_state(State.NAVIGATING)
        self.get_logger().info(
            f"Navigating to ({goal.pose.pose.position.x:.2f}, {goal.pose.pose.position.y:.2f}), "
            f"{self.standoff:.1f} m short of the target")
        self._send(self._nav, goal, self._nav_done, "Nav2")

    def _nav_done(self, ok, _):
        if ok:
            self._align()
        elif self._nav_retries < self.nav_retries_max:
            self._nav_retries += 1
            self.get_logger().warn(f"Nav2 failed, retrying ({self._nav_retries}/{self.nav_retries_max})")
            self._navigate()
        else:
            self._fail("Nav2 could not reach the standoff point")

    # ── REFINING ──────────────────────────────────────────────────────────────
    def _refine(self):
        self._set_state(State.REFINING)
        self._samples = []
        self._refine_from = self._now() + self.settle_time
        self._after(self.settle_time + self.refine_time, self._refine_done)

    def _refine_done(self):
        self._creep = False
        if self._samples:
            self._target.p = Point(x=median(s.x for s in self._samples),
                                   y=median(s.y for s in self._samples),
                                   z=median(s.z for s in self._samples))
            o = self._target_in(self.base_frame)
            spread = max(math.hypot(s.x - self._target.p.x, s.y - self._target.p.y) for s in self._samples)
            self.get_logger().info(
                f"Target refined from {len(self._samples)} detections (spread {spread * 100:.0f} cm): "
                f"{o.x:.2f} m ahead, {o.y:.2f} m left" if o else "Target refined")
        else:
            self._fail("not seen at the standoff point")
            return
        self._set_state(State.APPROACHING)
        self._approach_steps = 0
        self._approach_step()

    # ── ALIGNING / APPROACHING ────────────────────────────────────────────────
    def _align(self):
        self._set_state(State.ALIGNING)
        self._approach_steps = 0
        self._approach_step()

    def _approach_step(self):
        """One spin, drive or backup towards the current phase's distance; then again."""
        o = self._target_in(self.base_frame)
        if o is None:
            self._fail("cannot locate the target relative to the robot")
            return
        aligning = self._state == State.ALIGNING
        ahead = math.hypot(o.x, o.y)
        yaw_err = math.atan2(o.y, o.x)
        if not aligning:  # face a point lateral m right of the object
            yaw_err -= math.asin(min(1.0, self.lateral / max(ahead, 1e-3)))
        error = ahead - (self.standoff if aligning else self.pick_dist)
        dist_tol = self.standoff_tol if aligning else self.dist_tol
        yaw_tol = self.align_yaw_tol if aligning else self.yaw_tol

        if self._approach_steps >= self.approach_steps_max:
            if aligning:
                self._refine()  # close enough to look; the final approach corrects the rest
            elif self._in_reach(o):
                self._pick()
            else:
                self._fail(f"approach did not converge (target at {o.x:.2f}, {o.y:.2f})")
            return
        self._approach_steps += 1

        if abs(yaw_err) > yaw_tol:
            goal = Spin.Goal(target_yaw=float(yaw_err))
            goal.time_allowance.sec = 15
            self.get_logger().info(f"Approach: turning {math.degrees(yaw_err):.0f} deg to face the target")
            self._send(self._spin, goal, self._approach_move_done, "spin")
        elif error > dist_tol:
            speed = self.approach_speed / 2 if self._creep else self.approach_speed
            goal = DriveOnHeading.Goal(target=Point(x=float(error)), speed=float(speed))
            goal.time_allowance.sec = int(error / speed) + 10
            self.get_logger().info(f"Approach: driving {error:.2f} m forward")
            self._send(self._drive, goal, self._approach_move_done, "drive_on_heading")
        elif error < -dist_tol:
            goal = BackUp.Goal(target=Point(x=float(-error)), speed=float(self.approach_speed))
            goal.time_allowance.sec = int(-error / self.approach_speed) + 10
            self.get_logger().info(f"Approach: backing up {-error:.2f} m")
            self._send(self._backup, goal, self._approach_move_done, "backup")
        elif aligning:
            self._refine()
        else:
            self._pick()

    def _approach_move_done(self, ok, _):
        if ok:
            self._approach_step()
            return
        if self._state == State.ALIGNING:
            self.get_logger().warn("Align move stopped early, looking from here")
            self._refine()
            return
        o = self._target_in(self.base_frame)
        if o is not None and self._in_reach(o):
            self.get_logger().warn("Approach move stopped early, but the target is within reach")
            self._pick()
        elif o is not None and not self._creep and 0 < math.hypot(o.x, o.y) - self.pick_dist < 0.15:
            # drive_on_heading checks speed x simulate_ahead_time (2 s) ahead, so near
            # the end it sees the target itself; half speed halves that look-ahead.
            self.get_logger().warn("Approach move stopped short, creeping the rest of the way")
            self._creep = True
            self._approach_step()
        else:
            self._fail("approach move failed")

    def _in_reach(self, o: Point) -> bool:
        return self.reach_x[0] <= o.x <= self.reach_x[1] and abs(o.y - self.lateral) <= self.reach_y

    # ── PICKING ───────────────────────────────────────────────────────────────
    def _pick(self):
        o = self._target_in(self.arm_frame)
        if o is None:
            self._fail("cannot transform the target into the arm frame")
            return
        self._set_state(State.PICKING)
        bin_task = TASK_DROP[self._target.label]
        self.get_logger().info(
            f"Picking {self._target.label} at ({o.x:.3f}, {o.y:.3f}, {o.z:.3f}) in {self.arm_frame}, "
            f"then bin {bin_task}")
        self._arm_seq = [(TASK_PICK, o.x, o.y, o.z), (bin_task, 0.0, 0.0, 0.0), (TASK_REST, 0.0, 0.0, 0.0)]
        self._arm_idx = 0
        self._picked_ok = False
        self._arm_step()

    def _arm_step(self):
        if self._arm_idx >= len(self._arm_seq):
            self._clear_costmaps()
            if self._picked_ok:
                label = self._target.label
                self._in_bin[label] += 1
                self.get_logger().info(f"Done: {label} is in its bin "
                                       f"({self._in_bin[label]} of {self.bin_capacity})")
                self._reset()
                if self._in_bin[label] >= self.bin_capacity:
                    self.get_logger().info(f"The {label} bin is full: leaving {label} waste from now on")
                if self.finish_when_done and all(n >= self.bin_capacity for n in self._in_bin.values()):
                    self._finish("both bins are full")
            else:
                self._fail("pick failed")  # the arm is already back at rest
            return
        task, x, y, z = self._arm_seq[self._arm_idx]
        goal = RobotarmTask.Goal(task_number=task, x=float(x), y=float(y), z=float(z))
        self._send(self._arm, goal, self._arm_done, f"arm task {task}")

    def _arm_done(self, ok, result):
        task = self._arm_seq[self._arm_idx][0]
        ok = ok and result is not None and result.success
        if ok:
            if task in TASK_DROP.values():
                self._picked_ok = True
            self._arm_idx += 1
        elif task == TASK_REST:
            self.get_logger().error("Arm could not return to rest")
            self._arm_idx += 1
        else:
            self.get_logger().warn(f"Arm task {task} failed, returning the arm to rest")
            self._arm_seq = self._arm_seq[:self._arm_idx + 1] + [(TASK_REST, 0.0, 0.0, 0.0)]
            self._arm_idx += 1
        self._arm_step()

    def _clear_costmaps(self):
        for c in self._clear:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())
            else:
                self.get_logger().warn(f"{c.srv_name} not available, costmap not cleared")

    # ── RETURNING / FINISHED ──────────────────────────────────────────────────
    def _finish(self, why: str):
        self.get_logger().info(f"Mission complete: {why}. Returning to the start")
        self._set_state(State.RETURNING)
        if self._home is None:
            self._finished()
            return
        x, y, yaw = self._home
        nav = NavigateToPose.Goal()
        nav.pose.header.frame_id = self.global_frame
        nav.pose.header.stamp = self.get_clock().now().to_msg()
        nav.pose.pose.position.x = x
        nav.pose.pose.position.y = y
        nav.pose.pose.orientation.z = math.sin(yaw / 2)
        nav.pose.pose.orientation.w = math.cos(yaw / 2)
        retried = [False]

        def done(ok, _):
            if not ok and not retried[0]:
                retried[0] = True
                self.get_logger().warn("Could not reach the start, trying again")
                self._clear_costmaps()
                self._send(self._nav, nav, done, "Nav2 (return)")
                return
            if not ok:
                self.get_logger().warn("Could not reach the start, stopping here")
            self._finished()
        self._send(self._nav, nav, done, "Nav2 (return)")

    def _finished(self):
        self._set_state(State.FINISHED)
        minutes = (self._now() - self._started_at) / 60 if self._started_at else 0.0
        bins = ", ".join(f"bin {TASK_DROP[label]} ({label}): {n}" for label, n in self._in_bin.items())
        self.get_logger().info(f"FINISHED after {minutes:.1f} min | {bins} | "
                               f"targets given up on: {self._gave_up}")

    # ── Failure / reset ───────────────────────────────────────────────────────
    def _fail(self, why: str):
        self._gave_up += 1
        self.get_logger().warn(f"Giving up on this target: {why}")
        if self._seen_at is not None:  # where the object was last seen, on the map
            self._blacklist.append((self._seen_at.x, self._seen_at.y, self._now() + self.blacklist_time))
            self.get_logger().info(f"Ignoring waste near ({self._seen_at.x:.2f}, {self._seen_at.y:.2f}) "
                                   f"for {self.blacklist_time:.0f} s")
        self._reset()

    def _reset(self):
        self._run += 1
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        self._cancel_timer()
        self._target = None
        self._seen_at = None
        self._nav_retries = 0
        self._approach_steps = 0
        self._samples = []
        self._arm_seq = []
        self._arm_idx = 0
        self._explore_goal = None
        self._idle_until = self._now() + self.explore_wait
        self._accept_from = 0.0
        self._set_state(State.IDLE)
        self.get_logger().info("IDLE | looking for waste")


def main(args=None):
    rclpy.init(args=args)
    node = TaskManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
