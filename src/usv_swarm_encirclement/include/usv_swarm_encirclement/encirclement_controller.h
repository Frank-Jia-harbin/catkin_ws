#pragma once

#include <Eigen/Dense>

struct TargetState2D {
  double x;
  double y;
  double vx;
  double vy;
};

struct UsvState2D {
  int    id;
  double x;
  double y;
  double vx;
  double vy;
};

struct NeighborInfo {
  double alpha_i;
  double d_i;
  double alpha_prev;
  double alpha_next;
};

enum class EncirclementPhase {
  IDLE = 1,
  FORMATION = 2,
  MAINTAIN = 3,
  COMPLETED = 4
};

enum class StrategyType {
  NONE = 0,
  PURE_ENCIRCLEMENT = 1,
  ENCIRCLEMENT_PURSUIT = 2,
  PURE_PURSUIT = 3
};

class EncirclementController {
public:
  EncirclementController();

  void setParams(double V_max, double lambda, double k1, double k2);

  Eigen::Vector2d computeCommand(
    const UsvState2D& self,
    const TargetState2D& target,
    const NeighborInfo& nb_info,
    EncirclementPhase phase,
    StrategyType strategy);

  static double computeAlpha(double dx, double dy);
  static double normalizeAngle(double a_deg);

private:
  double V_max_;
  double lambda_;
  double k1_;
  double k2_;

  Eigen::Vector2d pureEncirclement(
    const UsvState2D& self,
    const TargetState2D& target,
    const NeighborInfo& nb_info);

  Eigen::Vector2d encirclementPursuit(
    const UsvState2D& self,
    const TargetState2D& target,
    const NeighborInfo& nb_info);

  Eigen::Vector2d purePursuit(
    const UsvState2D& self,
    const TargetState2D& target);
};
