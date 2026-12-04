#pragma once

#include <array>
#include <cstddef>
#include "MouseIO.h"

// END GOAL: identify V = kS*sign(v) + kV*v + kA*a for each loaded wheel.
// A motion profile describes the desired motion; these coefficients predict the
// voltage needed to follow it. Feedforward should do most of the work, leaving
// the velocity PID to reject disturbances and modeling error.
//
// Identification deliberately bypasses Robot, odometry filters, all PIDs, the
// profile, and maze navigation. Both wheels receive the same open-loop voltage.
// Raw positions and the PREVIOUS output are recorded before issuing a new output:
// the previous command caused the motion just observed, not the next command.
class SysId {
public:
  enum class Test { QuasistaticForward, QuasistaticReverse,
                    DynamicForward, DynamicReverse };
  enum class Phase { Idle, WaitPress, WaitRelease, Countdown, Running, Finished };
  struct Config {
    double period = 0.005;       // seconds; verify actual sample timing in CSV
    double countdown = 3.0;      // clear the runway after releasing the button
    double rampRate = 0.5;       // V/s; must reach moving speeds before timeout
    double stepVoltage = 4.0;    // V; conservative starting point, not a calibrated value
    double maxVoltage = 4.5;
    double maxDuration = 10.0;
    double maxDistance = 0.5;    // m, maximum excursion of EITHER wheel
    double maxSpeed = 0.35;      // m/s, raw interval speed of EITHER wheel
    double maxYawChange = 0.35; // radians; abort if equal voltage causes excessive turning
    double maxSampleGap = 0.025;// seconds; timing violations invalidate the experiment
  };
  static constexpr std::size_t capacity = 2100;
  explicit SysId(MouseIO &io) : io(io) {}
  SysId(MouseIO &io, Config config) : io(io), cfg(config) {}
  bool arm(Test test);           // ignored while a test owns the motors
  void tick();                  // nonblocking except IO polling; call frequently
  void exportCsv();             // ONLY after stopping; may block on serial output
  Phase phase() const { return state; }
  const char *stopReason() const { return reason; }

private:
  struct Sample {
    double time, inputStart, battery, leftDuty, rightDuty, left, right, yaw;
  };
  MouseIO &io;
  Config cfg;
  // Fixed allocation: no heap growth, serial writes, or formatting while moving.
  std::array<Sample, capacity> samples{};
  std::size_t count = 0;
  Phase state = Phase::Idle;
  Test test = Test::QuasistaticForward;
  const char *reason = "none";
  double deadline = 0, start = 0, lastSample = 0, inputStart = 0;
  double originLeft = 0, originRight = 0, originYaw = 0;
  double previousLeft = 0, previousRight = 0, duty = 0;
  void stop(const char *why);
  const char *name() const;
};
