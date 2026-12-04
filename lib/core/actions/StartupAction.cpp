#include "StartupAction.h"

#include "robot/Robot.h"

void StartupAction::run(Robot &r) {
  r.setGyroOffset(-r.getGyroYaw() - M_PI / 2.0);
  r.setWorldCoord(Pose{START_XY});
  canceled = true;
}

void DiagonalStartupAction::run(Robot &r) {
  r.setGyroOffset(-r.getGyroYaw() - DIAGONAL_START.theta);
  r.setWorldCoord(DIAGONAL_START);
  canceled = true;
}

DelayAction::DelayAction(double runTime) : runTime(runTime) {}

void DelayAction::run(Robot &r) {
  if (r.buttonPressed()) {
    go = true;
  }
  if (go) {
    time += r.getDt();
  }
  if (runTime <= time) {
    cancel();
    return;
  }
}

