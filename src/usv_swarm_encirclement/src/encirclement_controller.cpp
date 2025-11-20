#include "usv_swarm_encirclement/encirclement_controller.h"
#include <cmath>

EncirclementController::EncirclementController()
  : V_max_(2.0)
  , lambda_(1.0)
  , k1_(0.25e-4)
  , k2_(0.75)
{}

void EncirclementController::setParams(double V_max, double lambda, double k1, double k2)
{
  V_max_ = V_max;
  lambda_ = lambda;
  k1_ = k1;
  k2_ = k2;
}

double EncirclementController::computeAlpha(double dx, double dy)
{
  double ang = std::atan2(dy, dx) * 180.0 / M_PI;
  if (ang < 0) ang += 360.0;
  return ang;
}

double EncirclementController::normalizeAngle(double a)
{
  while (a < 0) a += 360.0;
  while (a >= 360) a -= 360.0;
  return a;
}

Eigen::Vector2d EncirclementController::computeCommand(
  const UsvState2D& self,
  const TargetState2D& target,
  const NeighborInfo& nb_info,
  EncirclementPhase phase,
  StrategyType strategy)
{
  switch (strategy) {
    case StrategyType::PURE_PURSUIT:
      return purePursuit(self, target);

    case StrategyType::PURE_ENCIRCLEMENT:
      return pureEncirclement(self, target, nb_info);

    case StrategyType::ENCIRCLEMENT_PURSUIT:
      return encirclementPursuit(self, target, nb_info);

    default:
      return Eigen::Vector2d::Zero();
  }
}

Eigen::Vector2d EncirclementController::purePursuit(
  const UsvState2D& self,
  const TargetState2D& target)
{
  Eigen::Vector2d p(self.x, self.y);
  Eigen::Vector2d t(target.x, target.y);
  Eigen::Vector2d dir = t - p;

  if (dir.norm() < 1e-6) return Eigen::Vector2d::Zero();
  dir.normalize();
  return V_max_ * dir;
}

Eigen::Vector2d EncirclementController::pureEncirclement(
  const UsvState2D& self,
  const TargetState2D& target,
  const NeighborInfo& nb_info)
{
  Eigen::Vector2d p(self.x, self.y);
  Eigen::Vector2d t(target.x, target.y);
  Eigen::Vector2d r = p - t;

  if (r.norm() < 1e-6)
    return Eigen::Vector2d::Zero();

  Eigen::Vector2d r_hat = r.normalized();
  Eigen::Vector2d t_ccw(-r_hat.y(), r_hat.x());

  return V_max_ * t_ccw;
}

Eigen::Vector2d EncirclementController::encirclementPursuit(
  const UsvState2D& self,
  const TargetState2D& target,
  const NeighborInfo& nb_info)
{
  Eigen::Vector2d p(self.x, self.y);
  Eigen::Vector2d t(target.x, target.y);
  Eigen::Vector2d r = p - t;

  double d = r.norm();
  if (d < 1e-6)
    return purePursuit(self, target);

  Eigen::Vector2d r_hat = r / d;
  Eigen::Vector2d t_ccw(-r_hat.y(), r_hat.x());

  double beta = M_PI/4;  // TODO 代价函数求 β_i

  double v_h = V_max_ * std::cos(beta);
  double v_s = V_max_ * std::sin(beta);

  return (-v_h) * r_hat + v_s * t_ccw;
}
