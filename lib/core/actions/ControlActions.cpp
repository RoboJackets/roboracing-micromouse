#include "ControlActions.h"

#include <array>
#include <limits>

#include "robot/Robot.h"

inline double wrapAngle(double a) {
  return std::atan2(std::sin(a), std::cos(a));
}

inline double arcRadius(const Pose &a, const Pose &b) {
  double chord = (b.xy - a.xy).hypot();
  double halfAngle = std::abs(wrapAngle(b.theta - a.theta)) / 2;
  return halfAngle > 1e-9 ? chord / (2 * std::sin(halfAngle))
                          : std::numeric_limits<double>::infinity();
}

inline double arcLength(const Pose &a, const Pose &b) {
  double dTheta = std::abs(wrapAngle(b.theta - a.theta));
  return dTheta > 1e-9 ? arcRadius(a, b) * dTheta : (b.xy - a.xy).hypot();
}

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

void DriveTimeAction::end(Robot &r) { r.driveDuty(0.0, 0.0); }

YawPIDAction::YawPIDAction(double setpoint) : setpoint(setpoint) {}

void YawPIDAction::run(Robot &r) {
  double measure_r = r.getWorldCoord().theta;
  double error_raw = setpoint - measure_r;
  error = wrapAngle(error_raw);

  double avgSpeed = 0.5 * (std::abs(r.getDriveSpeedLeft()) +
                           std::abs(r.getDriveSpeedRight()));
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
                                         double initialVelocity,
                                         double finalVelocity, double maxSpeed)
    : initialSpeed{initialVelocity}, finalSpeed{finalVelocity},
      constraints{maxSpeed, MAX_ACCEL_M_S2 * DRIVE_ACCEL_SCALE},
      profile(constraints), origin(origin), target(target) {}

void ProfiledDriveAction::run(Robot &r) {
  const std::array<Pose, 4> &irAvg = r.getSensorState();
  if ((irAvg[0].xy.y) < FRONT_WALL_STOP_DISTANCE) {
    r.io.printf("[drive] front wall stop\n");
    finalSpeed = 0;
    canceled = true;
    return;
  }

  Pose w = r.getWorldCoord();
  double dt = r.getDt();
  time += dt;

  double speed = (r.getDriveSpeedLeft() + r.getDriveSpeedRight()) / 2.0;
  double dist = (target - origin).hypot();
  auto dir = (target - origin).normalized();
  double measuredS = (w.xy - origin).dot(dir);

  bool velOk = (finalSpeed == 0) ? (std::abs(speed) < VEL_TOL) : true;
  bool distOk = (finalSpeed == 0) ? std::abs(dist - measuredS) < DRIVE_POS_TOL
                                  : measuredS >= dist - DRIVE_POS_TOL;
  if (distOk && velOk) {
    canceled = true;
    return;
  }

  auto ref = profile.calculate(time, {0, initialSpeed}, {dist, finalSpeed});

  double v = ref.velocity + positionPID.calculate(measuredS, ref.position, dt);
  v = std::clamp(v, -constraints.maxSpeed, constraints.maxSpeed);

  double c = 0;
  if (dist > 0) {
    const double pathHeading = std::atan2(dir.y, dir.x);
    const double psi = wrapAngle(w.theta - pathHeading);
    const double cosPsi = std::cos(psi);
    const double sinPsi = std::sin(psi);
    auto lateralOf = [&](const Pose &p) {
      return p.xy.x * cosPsi - p.xy.y * sinPsi;
    };

    const bool leftWall = std::abs(irAvg[2].xy.x) < IR_VALID_RANGE;
    const bool rightWall = std::abs(irAvg[3].xy.x) < IR_VALID_RANGE;

    double lateral;
    if (leftWall && rightWall) {
      lateral = 0.5 * (lateralOf(irAvg[2]) + lateralOf(irAvg[3]) +
                       IR_CENTER_OFFSET);
    } else if (leftWall) {
      lateral = lateralOf(irAvg[2]) - IR_LEFT_ONLY_SETPOINT;
    } else if (rightWall) {
      lateral = lateralOf(irAvg[3]) - IR_RIGHT_ONLY_SETPOINT;
    } else {
      lateral = (w.xy - origin).dot(WorldCoord{-dir.y, dir.x});
    }

    const double targetOffset =
        std::clamp(DRIVE_CROSS_TRACK_KP * lateral, -DRIVE_CROSS_TRACK_MAX_ANGLE,
                   DRIVE_CROSS_TRACK_MAX_ANGLE);
    if (!headingOffsetInit) {
      headingOffset = targetOffset;
      headingOffsetInit = true;
    } else {
      const double maxStep = DRIVE_HEADING_OFFSET_RATE * dt;
      headingOffset +=
          std::clamp(targetOffset - headingOffset, -maxStep, maxStep);
    }

    const double heading = pathHeading - headingOffset;
    c += gyroPID.calculate(-wrapAngle(heading - w.theta), 0, dt);
  }

  r.driveVelocity(v - c, v + c);
}

void ProfiledDriveAction::end(Robot &r) {
  if (finalSpeed == 0) {
    r.driveDuty(0, 0);
  } else {
    r.driveVelocity(finalSpeed, finalSpeed);
  }
}

ProfiledDriveActionDiagonal::ProfiledDriveActionDiagonal(WorldCoord origin,
                                                         WorldCoord target,
                                                         double initialVelocity,
                                                         double finalVelocity,
                                                         double maxSpeed)
    : constraints{maxSpeed, MAX_ACCEL_M_S2 * DRIVE_ACCEL_SCALE},
      profile(constraints), origin(origin), target(target),
      initialSpeed{initialVelocity}, finalSpeed{finalVelocity} {}

void ProfiledDriveActionDiagonal::run(Robot &r) {
  const std::array<Pose, 4> &ir = r.getSensorState();
  const std::array<Pose, 4> &irAvg = r.getAverageSensorState();
  // if ((irAvg[0].xy.y) < FRONT_WALL_STOP_DISTANCE) {
  //   r.io.printf("[drive] front wall stop\n");
  //   finalSpeed = 0;
  //   canceled = true;
  //   return;
  // }

  Pose w = r.getWorldCoord();
  double dt = r.getDt();
  time += dt;

  double speed = (r.getDriveSpeedLeft() + r.getDriveSpeedRight()) / 2.0;
  double dist = (target - origin).hypot();
  auto dir = (target - origin).normalized();
  double measuredS = (w.xy - origin).dot(dir);

  bool velOk = (finalSpeed == 0) ? (std::abs(speed) < VEL_TOL) : true;
  bool distOk = (finalSpeed == 0) ? std::abs(dist - measuredS) < DRIVE_POS_TOL
                                  : measuredS >= dist - DRIVE_POS_TOL;
  if (distOk && velOk) {
    canceled = true;
    return;
  }

  auto ref = profile.calculate(time, {0, initialSpeed}, {dist, finalSpeed});

  double v = ref.velocity + positionPID.calculate(measuredS, ref.position, dt);
  v = std::clamp(v, -constraints.maxSpeed, constraints.maxSpeed);

  double c = 0;
  if (dist > 0) {
    double heading = std::atan2(dir.y, dir.x);
    const bool leftWall = ir.at(0).xy.y < IR_DIAGONAL_RANGE;
    const bool rightWall = ir.at(1).xy.y < IR_DIAGONAL_RANGE;
    if (leftWall && (!rightWall || ir.at(0).xy.y < ir.at(1).xy.y)) {
      heading -= IR_DIAGONAL_CORRECTION;
    } else if (rightWall) {
      heading += IR_DIAGONAL_CORRECTION;
    } else {
      // const double lateral = (w.xy - origin).dot(WorldCoord{-dir.y, dir.x});
      // heading -= std::clamp(DRIVE_CROSS_TRACK_KP * lateral,
      //                       -DRIVE_CROSS_TRACK_MAX_ANGLE,
      //                       DRIVE_CROSS_TRACK_MAX_ANGLE);
    }
    c += gyroPID.calculate(-wrapAngle(heading - w.theta), 0, dt);
  }

  r.driveVelocity(v - c, v + c);
}

void ProfiledDriveActionDiagonal::end(Robot &r) {
  if (finalSpeed == 0) {
    r.driveDuty(0, 0);
  } else {
    r.driveVelocity(finalSpeed, finalSpeed);
  }
}

ProfiledRotationAction::ProfiledRotationAction(double targetTheta)
    : constraints{MAX_ROT_SPEED_RAD_S * ROTATION_MAX_SPEED_SCALE,
                  MAX_ROT_SPEED_RAD_S2 * ROTATION_ACCEL_SCALE},
      profile(constraints), targetTheta{targetTheta} {}

void ProfiledRotationAction::begin(Robot &r) {
  prevTheta = r.getWorldCoord().theta;
  sweep = wrapAngle(targetTheta - prevTheta);
  measured = 0;
  time = 0;
  settling = false;
}

void ProfiledRotationAction::run(Robot &r) {
  const double dt = r.getDt();
  time += dt;

  const double theta = r.getWorldCoord().theta;
  measured += wrapAngle(theta - prevTheta);
  prevTheta = theta;

  const double avgSpeed = 0.5 * (std::abs(r.getDriveSpeedLeft()) +
                                 std::abs(r.getDriveSpeedRight()));
  if (!settling && std::abs(sweep - measured) < ROTATION_POS_TOL &&
      avgSpeed < VEL_TOL)
    settling = true;

  if (settling) {
    r.driveDuty(0, 0);
    if (std::abs(r.getRotationRate()) < ROTATION_VEL_TOL)
      canceled = true;
    return;
  }

  auto ref = profile.calculate(time, {0, 0}, {sweep, 0});
  double omega =
      ref.velocity + positionPID.calculate(measured, ref.position, dt);
  omega = std::clamp(omega, -constraints.maxSpeed, constraints.maxSpeed);

  const double wheelSpeed = omega * WHEEL_SEPARATION_M / 2;
  r.driveVelocity(-wheelSpeed, wheelSpeed);
}

void ProfiledRotationAction::end(Robot &r) { r.driveDuty(0, 0); }

ProfiledCurveAction::ProfiledCurveAction(Pose origin, Pose target,
                                         double initialSpeed, double finalSpeed,
                                         double maxSpeed)

    : origin{origin}, target{target},
      constraints{maxSpeed > 0 ? maxSpeed
                               : std::sqrt(COEF_FRICTION * 9.81 *
                                           arcRadius(origin, target)) *
                                     CURVE_FRICTION_SPEED_SCALE,
                  MAX_ACCEL_M_S2 * CURVE_ACCEL_SCALE},
      profile(constraints), initialSpeed(initialSpeed), finalSpeed(finalSpeed),
      L(arcLength(origin, target)) {}

void ProfiledCurveAction::run(Robot &r) {
  Pose w = r.getWorldCoord();
  double dt = r.getDt();
  time += dt;

  double speed = (r.getDriveSpeedLeft() + r.getDriveSpeedRight()) / 2.0;
  traveled += speed * dt;
  double measuredS = traveled;
  double dTheta = target.theta - origin.theta;
  dTheta = wrapAngle(dTheta);
  double curvature =
      dTheta /
      L; // rate the angle changes with respect to distance along the curve

  bool velOk = (finalSpeed == 0) ? (std::abs(speed) < VEL_TOL) : true;
  bool distOk = (finalSpeed == 0) ? std::abs(L - measuredS) < DRIVE_POS_TOL
                                  : measuredS >= L;

  if (velOk && distOk) {
    canceled = true;
    return;
  }

  auto distRef = profile.calculate(time, {0, initialSpeed}, {L, finalSpeed});
  double v =
      distRef.velocity + positionPID.calculate(measuredS, distRef.position, dt);
  v = std::clamp(v, -constraints.maxSpeed, constraints.maxSpeed);

  double thetaRef = origin.theta + dTheta * std::clamp(measuredS / L, 0.0, 1.0);
  double headingErr = wrapAngle(thetaRef - w.theta);

  double omega = v * curvature + CURVE_HEADING_KP * headingErr;
  double halfTrack = WHEEL_SEPARATION_M / 2.0;

  r.driveVelocity(v - omega * halfTrack, v + omega * halfTrack);
}

void ProfiledCurveAction::end(Robot &r) {
  if (finalSpeed == 0) {
    r.driveDuty(0, 0);
  } else {
    r.driveVelocity(finalSpeed, finalSpeed);
  }
}
