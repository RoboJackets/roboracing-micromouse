#pragma once
#include "Action.h"
#include "Constants.h"
#include "Types.h"

// Pose the robot is placed at in the start cell (0, 0), facing +y (octant 0).
inline constexpr WorldCoord START_XY{CELL_SIZE_METERS / 2.0, ROBOT_LENGTH / 2};

inline const Pose DIAGONAL_START{
    {CELL_SIZE_METERS / 2.0 + ROBOT_LENGTH / 2 * std::cos(M_PI / 4.0),
     CELL_SIZE_METERS + ROBOT_LENGTH / 2 * std::sin(M_PI / 4.0)},
    M_PI / 4.0};

struct StartupAction : Action {

  void run(Robot &r) override;
};

struct DiagonalStartupAction : Action {

  void run(Robot &r) override;
};

struct DelayAction : Action {
  double time = 0;
  double runTime;
  bool go = false;

  DelayAction(double runTime);

  void run(Robot &r) override;
};
