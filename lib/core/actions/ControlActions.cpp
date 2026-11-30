#include "ControlActions.h"

#include <array>

#include "robot/Robot.h"

void StopAction::run(Robot &r) {
  r.driveDuty(0.0, 0.0);
  canceled = true;
}

DriveTimeAction::DriveTimeAction(double time, double speed)
    : finalTime(time), speed(speed) {}

void DriveTimeAction::run(Robot &r) {
  totalTime += r.getDt();
  if (totalTime > finalTime) {
    canceled = true;
    return;
  }
  r.driveDuty(speed, speed);
}

void DriveTimeAction::end(Robot &r) {
  r.driveDuty(0.0, 0.0);
}

YawPIDAction::YawPIDAction(double setpoint) : setpoint(setpoint) {}

void YawPIDAction::run(Robot &r) {
  double measure_r = r.getWorldCoord().theta;
  double error_raw = setpoint - measure_r;
  error = std::atan2(std::sin(error_raw), std::cos(error_raw));

  double avgSpeed =
      0.5 * (std::abs(r.getDriveSpeedLeft()) + std::abs(r.getDriveSpeedRight()));
  if (std::abs(error) < YAW_ANGLE_TOL && avgSpeed < VEL_TOL) {
    canceled = true;
    r.driveDuty(0.0, 0.0);
    p.resetAccum();
    return;
  }

  double c = p.calculate(-error, 0, r.getDt());
  r.driveVelocity(-c, c);
}

void YawPIDAction::end(Robot &r) {
  r.driveDuty(0.0, 0.0);
  r.resetPIDs();
  p.resetAccum();
}

ProfiledDriveAction::ProfiledDriveAction(WorldCoord origin, WorldCoord target,
                                         double initialVelocity, double finalVelocity,
                                         double maxSpeed)
    : initialSpeed{initialVelocity}, finalSpeed{finalVelocity},
      constraints{maxSpeed, MAX_ACCEL_M_S2 * DRIVE_ACCEL_SCALE},
      profile(constraints), origin(origin), target(target)
{

}

void ProfiledDriveAction::run(Robot &r) {
  Pose w = r.getWorldCoord();
  double dt = r.getDt();
  time += dt;

  double speed = (r.getDriveSpeedLeft() + r.getDriveSpeedRight()) / 2.0;
  double dist = (target - origin).hypot();
  auto dir = (target - origin).normalized();
  double measuredS = (w.xy - origin).dot(dir);

  bool velOk = (finalSpeed == 0) ? (std::abs(speed) < VEL_TOL) : true;
  bool distOk = (finalSpeed == 0) ? std::abs(dist - measuredS) < DRIVE_POS_TOL : measuredS >= dist - DRIVE_POS_TOL;  
  if (distOk && velOk) {
    canceled = true;
    return;
  }

  auto ref = profile.calculate(time, {0, initialSpeed}, {dist, finalSpeed});

  double v = ref.velocity + positionPID.calculate(measuredS, ref.position, dt);
  v = std::clamp(v, -constraints.maxSpeed, constraints.maxSpeed);

  r.driveVelocity(v, v);
}

void ProfiledDriveAction::end(Robot &r) {
  if (finalSpeed == 0) {
    r.driveDuty(0, 0);
  } else {
    r.driveVelocity(finalSpeed, finalSpeed);
  }
}

ProfiledRotationAction::ProfiledRotationAction(double angle)
    : constraints{MAX_ROT_SPEED_RAD_S * ROTATION_MAX_SPEED_SCALE,
                  MAX_ROT_SPEED_RAD_S2 * ROTATION_ACCEL_SCALE},
      profile(constraints), error(angle), setpoint(angle) {}

void ProfiledRotationAction::run(Robot &r) {
  double avgSpeed =
      0.5 * (std::abs(r.getDriveSpeedLeft()) + std::abs(r.getDriveSpeedRight()));
  bool velOk = (finalVelocity == 0) ? (avgSpeed < VEL_TOL) : true;
  r.io.printf("error: %f\tavgSpeed: %f\n", error, avgSpeed);
  if (std::abs(error) < ROTATION_POS_TOL && velOk) {
    canceled = true;
    return;
  }
  if (canceled) {
    return;
  }
  Pose w = r.getWorldCoord();
  if (!started) {
    prevTheta = w.theta;
    started = true;
  }
  double dTheta = w.theta - prevTheta;
  dTheta = std::atan2(std::sin(dTheta), std::cos(dTheta));
  measurement += dTheta;
  prevTheta = w.theta;
  error = setpoint - measurement;
  auto ref = profile.calculate(r.getDt(), {refPos, refVel}, {setpoint, finalVelocity});
  refPos = ref.position;
  refVel = ref.velocity;
  double omega = refVel + positionPID.calculate(measurement, refPos, r.getDt());
  omega = std::clamp(omega, -constraints.maxSpeed, constraints.maxSpeed);
  double wheelSpeed = omega * WHEEL_SEPARATION_M / 2;
  r.driveVelocity(-wheelSpeed, wheelSpeed);
}

void ProfiledRotationAction::end(Robot &r) {
  r.driveDuty(0, 0);
}

ProfiledCurveAction::ProfiledCurveAction(double radius, double angle,
                                         double finalVelocity, double maxSpeed)
    : constraints{maxSpeed > 0 ? maxSpeed
                               : std::sqrt(COEF_FRICTION * 9.81 * radius) *
                                     CURVE_FRICTION_SPEED_SCALE,
                  MAX_ACCEL_M_S2 * CURVE_ACCEL_SCALE},
      profile(constraints), finalVelocity(finalVelocity), radius(radius),
      setpoint(radius * angle), error(setpoint) {}

void ProfiledCurveAction::run(Robot &r) {
  double avgSpeed =
      0.5 * (std::abs(r.getDriveSpeedLeft()) + std::abs(r.getDriveSpeedRight()));
  bool velOk = (finalVelocity == 0) ? (avgSpeed < VEL_TOL) : true;
  r.io.printf("error: %f\tavgSpeed: %f\n", error, avgSpeed);
  if (std::abs(error) < CURVE_POS_TOL && velOk) {
    canceled = true;
    return;
  }
  if (canceled) {
    return;
  }
  Pose w = r.getWorldCoord();
  if (!started) {
    prevTheta = w.theta;
    double vForward = (r.getDriveSpeedLeft() + r.getDriveSpeedRight()) / 2.0;
    refPos = std::abs(measurement);
    refVel = vForward;
    started = true;
  }
  double dTheta = w.theta - prevTheta;
  dTheta = std::atan2(std::sin(dTheta), std::cos(dTheta));
  measurement += dTheta * radius;
  prevTheta = w.theta;
  error = setpoint - measurement;
  auto ref = profile.calculate(r.getDt(), {refPos, refVel},
                               {std::abs(setpoint), finalVelocity});
  refPos = ref.position;
  refVel = ref.velocity;
  double v =
      refVel + positionPID.calculate(std::abs(measurement), refPos, r.getDt());
  v = std::clamp(v, -constraints.maxSpeed, constraints.maxSpeed);
  double halfTrack = WHEEL_SEPARATION_M / 2.0;
  double outerRatio = (radius + halfTrack) / radius;
  double innerRatio = (radius - halfTrack) / radius;
  double c = 0;

  double vOuter = v * outerRatio + c;
  double vInner = v * innerRatio - c;

  if (setpoint > 0) {
    r.driveVelocity(vInner, vOuter);
  } else {
    r.driveVelocity(vOuter, vInner);
  }
}

void ProfiledCurveAction::end(Robot &r) {
  if (finalVelocity == 0) {
    r.driveDuty(0, 0);
  } else {
    r.driveVelocity(finalVelocity, finalVelocity);
  }
  irPID.resetAccum();
}
