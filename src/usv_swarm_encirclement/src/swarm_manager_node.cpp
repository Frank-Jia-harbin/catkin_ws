#include <ros/ros.h>
#include "usv_swarm_encirclement/UsvStateArray.h"
#include "usv_swarm_encirclement/SwarmEncirclementStatus.h"

class SwarmManager {
public:
  SwarmManager(ros::NodeHandle& nh)
  {
    sub_states_ = nh.subscribe("/usv_states", 1,
                               &SwarmManager::statesCallback, this);

    pub_status_ = nh.advertise<
      usv_swarm_encirclement::SwarmEncirclementStatus>(
        "/swarm_status", 1);

    nh.param("lambda", lambda_, 1.0);
    nh.param("d_s", d_s_, 5.0);
    nh.param("theta_s", theta_s_, 330.0);
    nh.param("theta_s_max", theta_s_max_, 360.0);
  }

private:
  ros::Subscriber sub_states_;
  ros::Publisher  pub_status_;

  double lambda_;
  double d_s_;
  double theta_s_;
  double theta_s_max_;

  int phase_ = 1;
  int strategy_ = 0;

  void statesCallback(
    const usv_swarm_encirclement::UsvStateArray::ConstPtr& msg)
  {
    double theta_G = 0;  // TODO 计算占用角
    double d_min = 0;    // TODO 最近距离

    if (theta_G < theta_s_max_) phase_ = 2;
    else phase_ = 3;

    if (d_min <= d_s_ && theta_G >= theta_s_)
      phase_ = 4;

    if (phase_ == 2) strategy_ = 1;
    else if (phase_ == 3) strategy_ = (lambda_ > 1 ? 3 : 2);

    usv_swarm_encirclement::SwarmEncirclementStatus s;
    s.theta_G = theta_G;
    s.d_min = d_min;
    s.phase = phase_;
    s.strategy = strategy_;
    s.lambda = lambda_;
    s.theta_s = theta_s_;
    s.theta_s_max = theta_s_max_;
    s.d_s = d_s_;

    pub_status_.publish(s);
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "swarm_manager");
  ros::NodeHandle nh("~");
  SwarmManager mgr(nh);
  ros::spin();
  return 0;
}
