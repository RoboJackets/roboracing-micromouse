#include "SysId.h"
#include <algorithm>
#include <cmath>


// Estimate V = kS * sign(v) + kV * v + kA * a for each loaded wheel.
// This file COLLECTS the input/output data

// Configure test types
const char *SysId::name() const {
  switch (test) {
  case Test::QuasistaticForward: return "quasistatic-forward";
  case Test::QuasistaticReverse: return "quasistatic-reverse";
  case Test::DynamicForward: return "dynamic-forward";
  case Test::DynamicReverse: return "dynamic-reverse";
  }
  // Defensive fallback if an enum value outside the four defined tests is used.
  return "unknown";
}

// Select a test and prepare its state.
bool SysId::arm(Test selected) {
  // Do not let a new selection overwrite a pending/running test
  if (state != Phase::Idle) return false;
  io.setMotorPwm(0, 0);
  // Reject invalid configuration before any experiment can start.
  if (!(cfg.period > 0 && cfg.countdown >= 0 && cfg.rampRate > 0 &&
        cfg.stepVoltage > 0 && cfg.maxVoltage > 0 && cfg.maxDuration > 0 &&
        cfg.maxDistance > 0 && cfg.maxSpeed > 0 && cfg.maxYawChange > 0 &&
        cfg.maxSampleGap >= cfg.period &&
        cfg.maxDuration / cfg.period + 2 < capacity)) return false;

  // Discard the old run's logical contents.
  test = selected;
  count = 0;
  duty = 0;
  reason = "none";
  state = Phase::WaitPress;
  return true;
}

void SysId::stop(const char *why) {
  // Zero on this hardware actively brakes. Never fit that braking phase as an
  // ordinary zero-voltage motor sample
  // Logging ends BEFORE this command.
  io.setMotorPwm(0, 0);
  duty = 0;
  // Preserve the termination cause for the exported data.
  reason = why;
  state = Phase::Finished;
}

// Called repeatedly from loop(). Each call advances the state machine only as
// far as appropriate.
void SysId::tick() {
  // Idle has no selected run; Finished retains the buffer until exportCsv().
  if (state == Phase::Idle || state == Phase::Finished) return;

  // Read the monotonic clock.
  const double now = io.now();

  // Stage 1: require a physical press after serial selection. 
  if (state == Phase::WaitPress) {
    if (io.buttonPressed()) state = Phase::WaitRelease;
    return;
  }

  // Stage 2: holding the initial button does not start the countdown. Release
  // establishes the countdown deadline and changes that button into an abort.
  if (state == Phase::WaitRelease) {
    if (!io.buttonPressed()) {
      deadline = now + cfg.countdown;
      state = Phase::Countdown;
    }
    return;
  }
  
  // Once the start button has been released, ANY subsequent press aborts.
  if (io.buttonPressed()) { stop("button-abort"); return; }

  // Stage 3: gives us time to clear the runway, then establish the
  // experiment's time/position origins while the motors are still stopped.
  if (state == Phase::Countdown) {
    if (now < deadline) return;
    io.poll(); // Refresh sensor measurements

    // start = origin for experiement elapsed time
    // lastSample = previous measurement time
    // inputStart = when the currently recorded motor command began. Updated for each motor command
    start = lastSample = inputStart = io.now(); // all of these values initialize to the same

    // establish inital positions
    originLeft = previousLeft = io.leftMeters(); 
    originRight = previousRight = io.rightMeters();
    originYaw = io.gyroYaw();

    // Reject invalid initial starting positions
    if (!(std::isfinite(originLeft) && std::isfinite(originRight) &&
          std::isfinite(originYaw) && std::isfinite(io.voltage()) && io.voltage() > 0)) {
      stop("invalid-sensor"); return;
    }
    state = Phase::Running;
    // The baseline has no driven input. The first scheduled sample issues the
    // ramp/step, so the complete first powered interval is represented in CSV.
    samples[count++] = {0, 0, io.voltage(), 0, 0,
                        originLeft, originRight, originYaw};
    deadline = start + cfg.period;
    return;
  }
  // Stage 4 (Running): sample only when due. Calls between deadlines do not
  // poll the sensors, change the voltage, or append duplicate measurements.
  if (now < deadline) return;
  io.poll();
  const double stamp = io.now(); // timestamp near encoder reads, after polling
  // elapsed drives the ramp and duration limit;dt is the measured sample
  // spacing, not the ideal configured period. Using actual dt matters when
  // polling or other work changes the timing of encoder measurements.
  const double elapsed = stamp - start;
  const double dt = stamp - lastSample;
  // Use raw encoder positions rather than odometry's filtered velocities.

  const double left = io.leftMeters(), right = io.rightMeters();
  const double yaw = io.gyroYaw(), battery = io.voltage();
  if (!(std::isfinite(battery) && battery > 0 && std::isfinite(left) &&
        std::isfinite(right) && std::isfinite(yaw))) {
    stop("invalid-sensor"); return;
  }
  // Stop on unusable timing rather than calculating speed from zero/negative dt
  // or continuing through an unexpectedly long interval with power still on.
  if (!(dt > 0 && dt <= cfg.maxSampleGap)) { stop("sample-gap"); return; }

  // The fixed array must never overflow, even if runtime
  // conditions differ from the sample count estimated when arming.
  if (count == capacity) { stop("buffer-full"); return; }

  // Duty/inputStart still describe the PREVIOUS command 
  // The next command is computed below only after recording this sample and checking limits. 
  // Both wheels receive the same duty but retain independent measured positions.
  // CSV times are relative to start; the supply value belongs to this sample.
  samples[count++] = {elapsed, inputStart - start, battery, duty, duty, left, right, yaw};

  // Keep the last valid driven sample, then brake if a limit has been reached.

  // Duration is the normal completion condition; the others constrain motion.
  if (elapsed >= cfg.maxDuration) { stop("duration"); return; }

  // Bound either wheel's absolute displacement from its initial position.
  if (std::max(std::abs(left - originLeft), std::abs(right - originRight)) >= cfg.maxDistance) {
    stop("distance-limit"); return;
  }
  // Position difference / actual dt gives each wheel's average interval speed.
  // Check the faster wheel instead of their average, which could hide a fault.
  if (std::max(std::abs((left - previousLeft) / dt),
               std::abs((right - previousRight) / dt)) >= cfg.maxSpeed) {
    stop("speed-limit"); return;
  }

  // Equal voltage can still make the robot turn if its two sides differ.
  // remainder(angle, 2*pi) wraps the departure into [-pi, pi], avoiding a false
  // large error when the gyro's reported angle crosses the wrap boundary.
  if (std::abs(std::remainder(yaw - originYaw, 2 * std::acos(-1.0))) >= cfg.maxYawChange) {
    stop("yaw-limit"); return;
  }

  // APPLY ACTION

  // Find direction and voltage pattern
  const bool reverse = test == Test::QuasistaticReverse || test == Test::DynamicReverse;
  const bool ramp = test == Test::QuasistaticForward || test == Test::QuasistaticReverse;


  double requestedVoltage;

  if (ramp) {
      requestedVoltage = cfg.rampRate * elapsed;
  } else {
      requestedVoltage = cfg.stepVoltage;
  }

  const double volts = std::min(cfg.maxVoltage, requestedVoltage);

  // Convert requested volts into PWM duty (volts / supply)
  duty = static_cast<int>(
      std::min(volts / battery, 1.0) * 255
  ) / 255.0;

  if (reverse) duty = -duty;

  // Apply the next open-loop command.
  io.setMotorPwm(duty, duty);

  // Timestamp just after issuing the command. The next sample will reference
  // this time. 
  inputStart = io.now();
  // Advance interval history only after all checks and the new command succeed.
  previousLeft = left;
  previousRight = right;
  lastSample = stamp;

  
  // Deadline = scheduled time for sensor measurement
  // Period = time between measurements
  // inputStart = actual time when we issued new motor command after measurement. 

  // Advance deadline to the next scheduled measurement time after inputStart
  do {
      deadline += cfg.period;
  } while (deadline <= inputStart);
}

// Export only after stopping
void SysId::exportCsv() {
  if (state != Phase::Finished) return;

  io.printf("# sysid,test=%s,stop=%s,samples=%u\n", name(), reason, static_cast<unsigned>(count));
  io.printf("test,time_s,input_start_s,battery_V,left_pwm,right_pwm,left_position_m,right_position_m,yaw_rad\n");
  // Only [0, count) contains this run's samples; unused/old array entries are
  // ignored. Decimal precision preserves timing and encoder resolution in CSV.
  for (std::size_t i = 0; i < count; ++i) {
    const auto &s = samples[i];
    io.printf("%s,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f,%.8f,%.6f\n",
              name(), s.time, s.inputStart, s.battery, s.leftDuty, s.rightDuty, s.left, s.right, s.yaw);
  }
  // The fitter rejects captures missing this marker as incomplete exports.
  io.printf("# end-sysid\n");
  state = Phase::Idle; // no automatic restart; operator must select another test
}
