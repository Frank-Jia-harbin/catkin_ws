#pragma once

#include <ros/ros.h>
#include <geometry_msgs/Pose2D.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <map>

#include "usv_capture/types.h"
#include "usv_capture/AgentStateArray.h"

namespace usv_capture {

class CaptureController
{
public:
  explicit CaptureController(ros::NodeHandle& nh, ros::NodeHandle& pnh);

  /// 每个控制周期由外部循环调用
  void spinOnce(double dt);

private:
  // ==== ROS ====
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Subscriber self_odom_sub_;
  ros::Subscriber target_odom_sub_;
  ros::Subscriber swarm_state_sub_;

  ros::Publisher  cmd_vel_pub_;

  // ==== 状态 ====
  AgentState2D self_state_;
  TargetState2D target_state_;
  std::map<int, AgentState2D> neighbors_;

  bool self_state_ready_{false};
  bool target_state_ready_{false};
  bool swarm_state_ready_{false};

  // ==== 参数 ====
  int self_id_{0};
  double control_rate_{20.0};

  // 论文算法的参数（你可根据第三章补充）
  // TODO: 根据论文第三章添加/修改这些参数
  double k_att_;
  double k_rep_;
  double k_form_;
  double desired_radius_;
  double max_linear_vel_;
  double max_angular_vel_;

  // ==== 回调函数 ====
  void selfOdomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  void targetOdomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  void swarmStateCallback(const usv_capture::AgentStateArray::ConstPtr& msg);

  // ==== 控制流程 ====
  bool isReady() const;
  geometry_msgs::Twist computeControlCommand(double dt);

  // === 算法相关函数（TODO：你根据论文填入具体内容） ===

  geometry_msgs::Twist computeCaptureLaw(
      const AgentState2D& self,
      const TargetState2D& target,
      const std::map<int, AgentState2D>& neighbors,
      double dt);

  geometry_msgs::Pose2D computeDesiredFormationPose(
      const AgentState2D& self,
      const TargetState2D& target,
      const std::map<int, AgentState2D>& neighbors);

  geometry_msgs::Twist computeTrackingControl(
      const AgentState2D& self,
      const geometry_msgs::Pose2D& desired_pose,
      double dt);

  geometry_msgs::Pose2D computeVirtualTarget(
      const TargetState2D& target,
      double prediction_horizon);

  geometry_msgs::Twist applyCollisionAvoidance(
      const AgentState2D& self,
      const std::map<int, AgentState2D>& neighbors,
      const geometry_msgs::Twist& u_raw);

  geometry_msgs::Twist saturateCommand(const geometry_msgs::Twist& cmd);
};

} // namespace usv_capture
