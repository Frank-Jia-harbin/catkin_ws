#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Pose2D.h>

#include "usv_swarm_encirclement/UsvState.h"
#include "usv_swarm_encirclement/UsvStateArray.h"
#include "usv_swarm_encirclement/SwarmEncirclementStatus.h"
#include "usv_swarm_encirclement/encirclement_controller.h"

class UsvAgent {
public:
  UsvAgent(ros::NodeHandle& nh)
  : nh_(nh)
  {
    nh_.param("id", id_, 0);

    sub_target_ = nh_.subscribe("/target_state", 1,
                                &UsvAgent::targetCallback, this);
    sub_swarm_  = nh_.subscribe("/usv_states", 1,
                                &UsvAgent::swarmCallback, this);
    sub_status_ = nh_.subscribe("/swarm_status", 1,
                                &UsvAgent::statusCallback, this);

    pub_cmd_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 1);
  }

  void spin()
  {
    ros::Rate rate(20);
    while (ros::ok()) {
      ros::spinOnce();
      controlStep();
      rate.sleep();
    }
  }

private:
  ros::NodeHandle nh_;
  int id_;

  TargetState2D target_;
  UsvState2D    self_;
  std::vector<UsvState2D> swarm_;

  EncirclementPhase phase_ = EncirclementPhase::IDLE;
  StrategyType      strategy_ = StrategyType::NONE;

  EncirclementController controller_;

  ros::Subscriber sub_target_;
  ros::Subscriber sub_swarm_;
  ros::Subscriber sub_status_;
  ros::Publisher  pub_cmd_;

  void targetCallback(const geometry_msgs::Pose2D::ConstPtr& msg)
  {
    target_.x = msg->x;
    target_.y = msg->y;
  }

  void swarmCallback(
    const usv_swarm_encirclement::UsvStateArray::ConstPtr& msg)
  {
    swarm_.clear();
    for (auto& s : msg->states) {
      UsvState2D u;
      u.id = s.id;
      u.x  = s.pose.x;
      u.y  = s.pose.y;
      u.vx = s.vel.x;
      u.vy = s.vel.y;

      if (u.id == id_) self_ = u;
      swarm_.push_back(u);
    }
  }

  void statusCallback(
    const usv_swarm_encirclement::SwarmEncirclementStatus::ConstPtr& msg)
  {
    phase_ = (EncirclementPhase)msg->phase;
    strategy_ = (StrategyType)msg->strategy;
  }

  void controlStep()
  {
    if (strategy_ == StrategyType::NONE)
      return;

    NeighborInfo nb; // TODO: 计算邻居信息

    Eigen::Vector2d v = controller_.computeCommand(
      self_, target_, nb, phase_, strategy_);

    geometry_msgs::Twist cmd;
    cmd.linear.x = v.x();
    cmd.linear.y = v.y();
    pub_cmd_.publish(cmd);
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "usv_agent_node");
  ros::NodeHandle nh("~");
  UsvAgent node(nh);
  node.spin();
  return 0;
}
