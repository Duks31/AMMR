// task_server: RobotarmTask action server for the Cika arm.
//
// Tasks (goal.task_number):
//   0  home, gripper open
//   1  drop into bin 1 (plastic, left rear), gripper open, forget the held object
//   2  drop into bin 2 (paper, right rear),  gripper open, forget the held object
//        The bins are at the edge of the arm's reach: over them the gripper can only
//        point outward and slightly up. The more it points up, the more the palm is
//        under the object, and on release the object slides down the palm and
//        misses the bin. So the arm leans back over the turntable and puts the grasp
//        point just past the bin centre with the gripper as level as reachable
//        (about 15 deg up). Named pose drop_1/drop_2 is the fallback.
//   3  pick the object whose centre is (x, y, z) in base_link:
//        open gripper -> pre-grasp (12 cm back along the approach line, with the
//        object in MoveIt's scene so the arm avoids it) -> straight in ->
//        close gripper -> attach the object to the gripper in MoveIt -> back out
//   4  rest, gripper closed
//   5  "pick" named pose (kept for the existing task_client)
//
// Typical sequence after the robot has parked in reach: 3 -> 1|2 -> 4.
//
// Pick geometry: the arm has 5 joints (turntable yaw, three pitch joints, gripper
// roll). The KDL solver in MoveIt runs position-only for this arm, so it cannot
// control which way the jaws point. Task 3 therefore solves its own small IK:
// gripper position plus jaw direction (a downward approach pitch in the vertical
// plane through the turntable), with the gripper roll set so the jaws close in
// that plane. It tries several pitches and plans the joint targets with MoveIt.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "cika_manipulator/action/robotarm_task.hpp"
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include <Eigen/Dense>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

using namespace std::placeholders;
using RobotarmTask = cika_manipulator::action::RobotarmTask;
using GoalHandle = rclcpp_action::ServerGoalHandle<RobotarmTask>;
using MoveGroup = moveit::planning_interface::MoveGroupInterface;

namespace cika_manipulator
{

namespace
{
constexpr char kTargetId[] = "pick_target";   // object in the scene while approaching
constexpr char kHeldId[] = "held_object";     // object attached to the gripper
constexpr char kGripperLink[] = "gripper_mount_1";
}  // namespace

class TaskServer : public rclcpp::Node
{
public:
  explicit TaskServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("task_server", options)
  {
    // Gripper angle for "open". NaN = use the SRDF named state "open" (real robot:
    // servo at 180 deg). The sim jaws rotate by the full angle and cross over past
    // ~1.5 rad, so the sim launch sets this to the widest sim opening (~1.3 rad).
    gripper_open_ = declare_parameter("gripper_open_position", std::numeric_limits<double>::quiet_NaN());
    // Distance from the gripper_mount_1 origin to the grasp point between the jaws.
    // The palm ends at 0.093 and the jaw tips at 0.149. An upright object cut by a
    // tilted jaw plane reaches r / cos(pitch) towards the palm, so the grasp point
    // sits deep in the jaws and shallow pitches are tried first.
    grasp_offset_ = declare_parameter("grasp_offset", 0.14);
    pregrasp_distance_ = declare_parameter("pregrasp_distance", 0.12);
    approach_pitches_deg_ = declare_parameter(
        "approach_pitches_deg", std::vector<double>{40.0, 30.0, 50.0, 60.0, 70.0, 80.0});
    velocity_scaling_ = declare_parameter("velocity_scaling", 0.1);
    held_object_radius_ = declare_parameter("held_object_radius", 0.035);
    // Grip upright objects above their middle, at this fraction of their height
    // (object on the floor: height = 2 x centre z). From above, a tilted jaw plane
    // cuts a tall object in a long slanted section whose upper end would meet the
    // palm; gripping high puts that end at the object's top, clear of the palm.
    grasp_height_fraction_ = declare_parameter("grasp_height_fraction", 0.75);
    // Bin centres (x, y) in the planning frame (base_footprint), from base_link.stl.
    bin_xy_[0] = declare_parameter("bin_1_xy", std::vector<double>{-0.223, 0.233});
    bin_xy_[1] = declare_parameter("bin_2_xy", std::vector<double>{-0.223, -0.233});
    // Lowest grasp-point height for releasing (rim at 0.434), and the gripper tilts
    // to try (deg, negative = pointing up), least tilted first.
    drop_height_ = declare_parameter("drop_height", 0.47);
    drop_pitches_deg_ = declare_parameter(
        "drop_pitches_deg", std::vector<double>{-14.0, -17.0, -20.0, -24.0, -28.0, -33.0});

    RCLCPP_INFO(get_logger(), "Starting the Cika arm task server");
    action_server_ = rclcpp_action::create_server<RobotarmTask>(
        this, "task_server",
        std::bind(&TaskServer::goalCallback, this, _1, _2),
        std::bind(&TaskServer::cancelCallback, this, _1),
        std::bind(&TaskServer::acceptedCallback, this, _1));
  }

private:
  rclcpp_action::Server<RobotarmTask>::SharedPtr action_server_;
  std::shared_ptr<MoveGroup> arm_, gripper_;
  std::unique_ptr<moveit::planning_interface::PlanningSceneInterface> scene_;
  double grasp_height_fraction_;
  double gripper_open_, grasp_offset_, pregrasp_distance_, velocity_scaling_, held_object_radius_;
  std::vector<double> approach_pitches_deg_;
  std::vector<double> bin_xy_[2];
  double drop_height_;
  std::vector<double> drop_pitches_deg_;

  rclcpp_action::GoalResponse goalCallback(const rclcpp_action::GoalUUID&,
                                           std::shared_ptr<const RobotarmTask::Goal> goal)
  {
    RCLCPP_INFO(get_logger(), "Received goal request for Task Number: %d", goal->task_number);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse cancelCallback(const std::shared_ptr<GoalHandle>)
  {
    RCLCPP_INFO(get_logger(), "EMERGENCY STOP: Canceling goal");
    if (arm_) arm_->stop();
    if (gripper_) gripper_->stop();
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void acceptedCallback(const std::shared_ptr<GoalHandle> goal_handle)
  {
    // Run in its own thread so the node keeps spinning (MoveIt needs joint states).
    std::thread{std::bind(&TaskServer::execute, this, _1), goal_handle}.detach();
  }

  void setup()
  {
    if (arm_) return;
    arm_ = std::make_shared<MoveGroup>(shared_from_this(), "arm");
    gripper_ = std::make_shared<MoveGroup>(shared_from_this(), "gripper");
    for (auto& g : {arm_, gripper_}) {
      g->setMaxVelocityScalingFactor(velocity_scaling_);
      g->setMaxAccelerationScalingFactor(velocity_scaling_);
    }
    gripper_->setGoalJointTolerance(0.01);
    scene_ = std::make_unique<moveit::planning_interface::PlanningSceneInterface>();
    RCLCPP_INFO(get_logger(), "Planning frame: %s. Waiting 2 s for joint states.",
                arm_->getPlanningFrame().c_str());
    rclcpp::sleep_for(std::chrono::seconds(2));
  }

  // ── Small motion helpers ────────────────────────────────────────────────
  // Plan and execute the arm's current target. RRTConnect's shortcut smoothing
  // occasionally returns a path with a state in collision ("Computed path is not
  // valid"): plan again rather than fail the task. Execution failures are final.
  bool moveArm()
  {
    for (int attempt = 1; attempt <= 3; ++attempt) {
      const auto code = arm_->move();
      if (code == moveit::core::MoveItErrorCode::SUCCESS) return true;
      if (code != moveit::core::MoveItErrorCode::PLANNING_FAILED &&
          code != moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN)
        return false;
      RCLCPP_WARN(get_logger(), "Arm planning failed (attempt %d of 3)", attempt);
    }
    return false;
  }

  bool moveArmNamed(const std::string& name)
  {
    arm_->setNamedTarget(name);
    return moveArm();
  }

  bool moveArmJoints(const std::vector<double>& q)
  {
    arm_->setJointValueTarget(q);
    return moveArm();
  }

  bool openGripper()
  {
    if (std::isnan(gripper_open_)) {
      gripper_->setNamedTarget("open");
    } else {
      gripper_->setJointValueTarget("left_gripper_1_joint", gripper_open_);
    }
    return gripper_->move() == moveit::core::MoveItErrorCode::SUCCESS;
  }

  bool closeGripper()
  {
    // On an object the jaws stop at contact before reaching "closed"; with
    // open-loop controllers the move still completes.
    gripper_->setNamedTarget("closed");
    return gripper_->move() == moveit::core::MoveItErrorCode::SUCCESS;
  }

  // ── Scene helpers ───────────────────────────────────────────────────────
  void addTargetToScene(const Eigen::Vector3d& p_model)
  {
    moveit_msgs::msg::CollisionObject obj;
    obj.header.frame_id = arm_->getPlanningFrame();
    obj.id = kTargetId;
    shape_msgs::msg::SolidPrimitive cyl;
    cyl.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    // From the floor to 6 cm above the object's centre, slightly wider than a can.
    const double top = p_model.z() + 0.06;
    cyl.dimensions = {top, 0.04};  // height, radius
    geometry_msgs::msg::Pose pose;
    pose.position.x = p_model.x();
    pose.position.y = p_model.y();
    pose.position.z = top / 2.0;
    pose.orientation.w = 1.0;
    obj.primitives.push_back(cyl);
    obj.primitive_poses.push_back(pose);
    obj.operation = moveit_msgs::msg::CollisionObject::ADD;
    scene_->applyCollisionObject(obj);
  }

  void removeFromScene(const std::string& id)
  {
    moveit_msgs::msg::CollisionObject obj;
    obj.header.frame_id = arm_->getPlanningFrame();
    obj.id = id;
    obj.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    scene_->applyCollisionObject(obj);
  }

  void attachHeldObject()
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = kGripperLink;
    aco.object.header.frame_id = kGripperLink;
    aco.object.id = kHeldId;
    shape_msgs::msg::SolidPrimitive sphere;
    sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
    sphere.dimensions = {held_object_radius_};
    geometry_msgs::msg::Pose pose;
    pose.position.x = grasp_offset_;
    pose.orientation.w = 1.0;
    aco.object.primitives.push_back(sphere);
    aco.object.primitive_poses.push_back(pose);
    aco.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    aco.touch_links = {kGripperLink, "left_gripper_1", "right_gripper_1"};
    scene_->applyAttachedCollisionObject(aco);
  }

  void forgetHeldObject()
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = kGripperLink;
    aco.object.id = kHeldId;
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    scene_->applyAttachedCollisionObject(aco);
    removeFromScene(kHeldId);
  }

  // ── Grasp IK ────────────────────────────────────────────────────────────
  // Joint values that put the grasp point (grasp_offset_ along gripper x) at
  // `grasp_point` with gripper x along `dir`, jaws closing in the plane that
  // contains `dir` and the horizontal. All vectors in the planning (model) frame.
  std::optional<std::vector<double>> solveGrasp(const Eigen::Vector3d& grasp_point,
                                                const Eigen::Vector3d& dir,
                                                const std::vector<std::vector<double>>& seeds)
  {
    moveit::core::RobotState st(*arm_->getCurrentState());
    const auto* jmg = st.getJointModelGroup("arm");
    const auto& joints = jmg->getActiveJointModels();  // turntable, lower, center, upper, mount
    const Eigen::Vector3d mount_target = grasp_point - grasp_offset_ * dir;

    auto fk = [&](const std::vector<double>& q) {
      st.setJointGroupPositions(jmg, q);
      st.updateLinkTransforms();
      return st.getGlobalLinkTransform(kGripperLink);
    };
    auto residual = [&](const std::vector<double>& q) {
      const Eigen::Isometry3d t = fk(q);
      Eigen::Matrix<double, 6, 1> r;
      r.head<3>() = t.translation() - mount_target;
      r.tail<3>() = 0.3 * (t.linear().col(0) - dir);  // 0.3 m per unit of direction error
      return r;
    };
    auto clampToBounds = [&](std::vector<double>& q) {
      for (size_t i = 0; i < q.size(); ++i) {
        const auto& b = joints[i]->getVariableBounds()[0];
        q[i] = std::clamp(q[i], b.min_position_, b.max_position_);
      }
    };
    auto levelJaws = [&](std::vector<double>& q) {
      // Roll the gripper (joint 4) so its y axis is horizontal.
      const Eigen::Isometry3d t = fk(q);
      const Eigen::Vector3d y = t.linear().col(1), z = t.linear().col(2);
      const double delta = std::atan2(-y.z(), z.z());
      const auto& b = joints[4]->getVariableBounds()[0];
      for (double cand : {q[4] + delta, q[4] + delta + M_PI, q[4] + delta - M_PI}) {
        if (cand >= b.min_position_ && cand <= b.max_position_) {
          q[4] = cand;
          return;
        }
      }
    };

    for (auto q : seeds) {
      for (int round = 0; round < 3; ++round) {
        for (int it = 0; it < 60; ++it) {  // damped Gauss-Newton on joints 0-3
          const auto r = residual(q);
          if (r.norm() < 1e-4) break;
          Eigen::Matrix<double, 6, 4> jac;
          for (int j = 0; j < 4; ++j) {
            auto qh = q;
            qh[j] += 1e-6;
            jac.col(j) = (residual(qh) - r) / 1e-6;
          }
          const Eigen::Matrix4d a = jac.transpose() * jac + 1e-4 * Eigen::Matrix4d::Identity();
          const Eigen::Vector4d dq = -a.ldlt().solve(jac.transpose() * r);
          for (int j = 0; j < 4; ++j) q[j] += std::clamp(dq[j], -0.3, 0.3);
          clampToBounds(q);
        }
        levelJaws(q);
      }
      const Eigen::Isometry3d t = fk(q);
      const double pos_err = (t.translation() - mount_target).norm();
      const double dir_err = std::acos(std::clamp(t.linear().col(0).dot(dir), -1.0, 1.0));
      st.setJointGroupPositions(jmg, q);
      if (pos_err < 0.005 && dir_err < 0.06 && st.satisfiesBounds(jmg)) return q;
    }
    return std::nullopt;
  }

  bool pick(double x, double y, double z)
  {
    // Object centre: base_link -> planning frame.
    const auto state = arm_->getCurrentState();
    const Eigen::Isometry3d t_base = state->getGlobalLinkTransform("base_link");
    const Eigen::Vector3d obj = t_base * Eigen::Vector3d(x, y, z);
    const Eigen::Vector3d axis = state->getGlobalLinkTransform("turntable_1").translation();
    const double yaw = std::atan2(obj.y() - axis.y(), obj.x() - axis.x());
    RCLCPP_INFO(get_logger(), "Pick: object at (%.3f, %.3f, %.3f) in %s, yaw %.0f deg",
                obj.x(), obj.y(), obj.z(), arm_->getPlanningFrame().c_str(), yaw * 180 / M_PI);

    Eigen::Vector3d grasp = obj;
    if (obj.z() > 0.0 && obj.z() < 0.25) grasp.z() = 2.0 * obj.z() * grasp_height_fraction_;

    std::vector<double> current;
    state->copyJointGroupPositions("arm", current);
    // Seeds: where the arm is, and a reaching-forward shape turned toward the object.
    // The turntable's range is 0..2pi with straight ahead at 0, so an object right
    // of centre (yaw < 0) is reached at yaw + 2pi: almost a full turn. The task
    // manager stops with the object a little left of centre to avoid that.
    const double tt = yaw < 0.0 ? yaw + 2.0 * M_PI : yaw;
    const std::vector<std::vector<double>> seeds = {
        current, {tt, 3.0, -0.8, -3.1, 2.7}, {tt, 2.5, -0.5, -2.5, 1.5}, {tt, 2.0, -1.2, -2.0, 1.5}};

    std::optional<std::vector<double>> q_pre, q_grasp;
    for (double pitch_deg : approach_pitches_deg_) {
      const double p = pitch_deg * M_PI / 180.0;
      const Eigen::Vector3d dir(std::cos(p) * std::cos(yaw), std::cos(p) * std::sin(yaw), -std::sin(p));
      q_grasp = solveGrasp(grasp, dir, seeds);
      if (!q_grasp) continue;
      q_pre = solveGrasp(grasp - pregrasp_distance_ * dir, dir, {*q_grasp});
      if (q_pre) {
        RCLCPP_INFO(get_logger(), "Pick: approaching at %.0f deg down", pitch_deg);
        break;
      }
    }
    if (!q_pre || !q_grasp) {
      RCLCPP_ERROR(get_logger(), "Pick: object out of reach at every approach angle");
      return false;
    }

    if (!openGripper()) return false;
    addTargetToScene(obj);
    const bool reached_pre = moveArmJoints(*q_pre);
    removeFromScene(kTargetId);
    if (!reached_pre) {
      RCLCPP_ERROR(get_logger(), "Pick: no collision-free path to the pre-grasp pose");
      return false;
    }
    if (!moveArmJoints(*q_grasp)) return false;
    closeGripper();
    attachHeldObject();
    rclcpp::sleep_for(std::chrono::milliseconds(500));  // let the grip settle
    if (!moveArmJoints(*q_pre)) {
      RCLCPP_ERROR(get_logger(), "Pick: could not lift back out");
      return false;
    }
    return true;
  }

  // Release the held object over bin 1 or 2.
  bool drop(int bin)
  {
    const auto state = arm_->getCurrentState();
    const Eigen::Vector3d axis = state->getGlobalLinkTransform("turntable_1").translation();
    const Eigen::Vector2d centre(bin_xy_[bin - 1][0], bin_xy_[bin - 1][1]);
    const Eigen::Vector2d out = (centre - axis.head<2>()).normalized();  // away from the arm
    // The arm reaches the bin leaning back over the turntable: turntable at the
    // bin direction + 180 deg, lower arm near upright, upper arm folded back.
    const double yaw = std::atan2(out.y(), out.x());
    const double back = std::fmod(yaw + M_PI, 2.0 * M_PI);  // turntable range is 0..2pi

    std::vector<double> current;
    state->copyJointGroupPositions("arm", current);
    const std::vector<std::vector<double>> seeds = {
        {back, 0.3, -0.02, -3.1, 1.5}, {back, 0.4, -0.1, -2.9, 1.5}, current};

    for (double pitch_deg : drop_pitches_deg_) {
      for (double height = drop_height_; height < drop_height_ + 0.09; height += 0.02) {
        // Aim 1-2 cm past the centre: a released object drifts back towards the palm.
        for (double beyond : {0.015, 0.0, 0.03}) {
          const double p = pitch_deg * M_PI / 180.0;
          const Eigen::Vector3d dir(std::cos(p) * out.x(), std::cos(p) * out.y(), -std::sin(p));
          const Eigen::Vector2d xy = centre + beyond * out;
          const auto q = solveGrasp(Eigen::Vector3d(xy.x(), xy.y(), height), dir, seeds);
          if (!q) continue;
          if (!moveArmJoints(*q)) continue;  // e.g. no collision-free path
          RCLCPP_INFO(get_logger(), "Drop: over bin %d at %.2f m, gripper %.0f deg up", bin,
                      height, -pitch_deg);
          return openGripper();
        }
      }
    }
    const std::string name = bin == 1 ? "drop_1" : "drop_2";
    RCLCPP_WARN(get_logger(), "Drop: no pose over bin %d found, using named pose %s", bin,
                name.c_str());
    return moveArmNamed(name) && openGripper();
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Executing goal...");
    setup();
    const auto goal = goal_handle->get_goal();
    bool ok = false;

    switch (goal->task_number) {
      case 0:
        ok = moveArmNamed("home") && openGripper();
        break;
      case 1:
      case 2:
        ok = drop(goal->task_number);
        if (ok) {
          rclcpp::sleep_for(std::chrono::milliseconds(500));  // let it fall clear
          forgetHeldObject();
        }
        break;
      case 3:
        ok = pick(goal->x, goal->y, goal->z);
        break;
      case 4:
        ok = moveArmNamed("rest");
        if (ok) closeGripper();
        break;
      case 5:
        ok = moveArmNamed("pick");
        break;
      default:
        RCLCPP_ERROR(get_logger(), "Invalid Task Number provided!");
    }

    auto result = std::make_shared<RobotarmTask::Result>();
    result->success = ok;
    if (ok) {
      RCLCPP_INFO(get_logger(), "Task %d completed successfully.", goal->task_number);
      goal_handle->succeed(result);
    } else {
      RCLCPP_ERROR(get_logger(), "Task %d failed.", goal->task_number);
      goal_handle->abort(result);
    }
  }
};

}  // namespace cika_manipulator

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // use_sim_time comes from the launch file (is_sim). Do not override it here:
  // NodeOptions overrides beat launch parameters, which froze the sim's arm.
  auto node = std::make_shared<cika_manipulator::TaskServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
