#pragma once
#include "Action.h"
#include "Commands.h"
#include "Constants.h"
#include "ControlAlgorithms.h"
#include "Tuning.h"
#include "Types.h"
#include <cmath>

struct StopAction : Action {
  void run(Robot &r) override;
};

struct DriveTimeAction : Action {
  double totalTime = 0;
  double finalTime;
  double speed;

  DriveTimeAction(double time, double speed);

  void run(Robot &r) override;
  void end(Robot &r) override;
};

struct YawPIDAction : Action {
  double error = 0;
  int count = 0;

  PID p{rot90PIDConstants};
  double setpoint;

  YawPIDAction(double setpoint);

  void run(Robot &r) override;
  void end(Robot &r) override;
};

struct ProfiledDriveAction : Action {
  KinematicConstraints constraints;
  TrapezoidalProfile profile;
  PID positionPID{profilePIDConstants};

  WorldCoord origin;
  WorldCoord target;

  double initialSpeed;
  double finalSpeed;
  double time = 0;

  ProfiledDriveAction(WorldCoord origin, WorldCoord target,
                      double initialSpeed, double finalSpeed,
                      double maxSpeed);
  PID gyroPID = PID{rot90PIDConstants};
  double headingOffset = 0;
  bool headingOffsetInit = false;

  void run(Robot &r) override;
  void end(Robot &r) override;
};

struct ProfiledDriveActionDiagonal : Action {
  KinematicConstraints constraints;
  TrapezoidalProfile profile;
  PID positionPID{profilePIDConstants};

  WorldCoord origin;
  WorldCoord target;

  double initialSpeed;
  double finalSpeed;
  double time = 0;

  ProfiledDriveActionDiagonal(WorldCoord origin, WorldCoord target,
                              double initialSpeed, double finalSpeed,
                              double maxSpeed = DRIVE_DEFAULT_MAX_SPEED);
  PID gyroPID = PID{diagonalGyroPIDConstants};

  void run(Robot &r) override;
  void end(Robot &r) override;
};

struct ProfiledRotationAction : Action {
  KinematicConstraints constraints;
  TrapezoidalProfile profile;
  PID positionPID{profilePIDConstants};

  double targetTheta;
  double sweep = 0;
  double measured = 0;
  double prevTheta = 0;
  double time = 0;
  bool settling = false;

  explicit ProfiledRotationAction(double targetTheta);

  void begin(Robot &r) override;
  void run(Robot &r) override;
  void end(Robot &r) override;
};

struct ProfiledCurveAction : Action {
  KinematicConstraints constraints;
  TrapezoidalProfile profile;
  PID positionPID{profilePIDConstants};

  Pose origin;
  Pose target;

  double initialSpeed;
  double finalSpeed;
  double time = 0;

  double L;     // length of the arc from origin to target
  double traveled = 0;  // distance travelled along the arc, integrated from wheel speed

  ProfiledCurveAction(Pose origin, Pose target,
                      double initialSpeed, double finalSpeed,
                      double maxSpeed);

  void run(Robot &r) override;
  void end(Robot &r) override;
};
