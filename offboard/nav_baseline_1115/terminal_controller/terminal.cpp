#include "terminal_control.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace trace
{
class TerminalController : public nav2_core::Controller
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &, std::string,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    tf_ = tf;
    costmap_ = costmap;
  }
  void activate() override {}
  void deactivate() override {}
  void cleanup() override {}

  void setPlan(const nav_msgs::msg::Path & plan) override
  {
    if (plan.poses.empty()) {
      throw nav2_core::PlannerException("terminal plan is empty");
    }
    goal_ = plan.poses.back();
    goal_.header = plan.header;
    phase_ = Phase::Align;
  }

  void setSpeedLimit(const double & value, const bool & percentage) override
  {
    speed_ = value < 0 ? .038 : std::clamp(percentage ? .038 * value / 100 : value, 0., .038);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist &,
    nav2_core::GoalChecker *) override
  {
    using nav2_core::PlannerException;
    auto target = goal_;
    target.header.stamp = pose.header.stamp;
    try {
      target = tf_->transform(target, pose.header.frame_id, tf2::durationFromSec(.15));
    } catch (const tf2::TransformException & error) {
      throw PlannerException(error.what());
    }
    double x = pose.pose.position.x;
    double y = pose.pose.position.y;
    double yaw = tf2::getYaw(pose.pose.orientation);
    const double dx = target.pose.position.x - x;
    const double dy = target.pose.position.y - y;
    const double distance = std::hypot(dx, dy);
    if (!std::isfinite(distance) || distance > .60) {
      throw PlannerException("terminal target exceeds the local approach bound");
    }
    constexpr double tau = 6.283185307179586;
    const auto drive = terminal_command(phase_, distance,
      std::remainder(std::atan2(dy, dx) - yaw, tau),
      std::remainder(tf2::getYaw(target.pose.orientation) - yaw, tau), speed_);
    if (!std::isfinite(drive.forward) || !std::isfinite(drive.turn)) {
      throw PlannerException("terminal velocity is invalid");
    }
    auto * grid = costmap_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const auto footprint = costmap_->getRobotFootprint();
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(grid);
    // Check the full footprint along the one-second stop horizon.
    for (int step = 0; step <= 20; ++step) {
      unsigned int mx, my;
      if (!checker.worldToMap(x, y, mx, my) ||
        checker.pointCost(mx, my) >= nav2_costmap_2d::LETHAL_OBSTACLE ||
        checker.footprintCostAtPose(x, y, yaw, footprint) >= nav2_costmap_2d::LETHAL_OBSTACLE)
      {
        throw PlannerException("terminal approach intersects a costmap obstacle");
      }
      x += drive.forward * .05 * std::cos(yaw);
      y += drive.forward * .05 * std::sin(yaw);
      yaw += drive.turn * .05;
    }
    geometry_msgs::msg::TwistStamped command;
    command.header = pose.header;
    command.twist.linear.x = drive.forward;
    command.twist.angular.z = drive.turn;
    return command;
  }

private:
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  geometry_msgs::msg::PoseStamped goal_;
  Phase phase_ = Phase::Align;
  double speed_ = .038;
};
}
PLUGINLIB_EXPORT_CLASS(trace::TerminalController, nav2_core::Controller)
