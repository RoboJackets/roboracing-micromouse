#pragma once
#include <cmath>

struct WorldCoord {
  double x = 0;
  double y = 0;

  WorldCoord operator-() const {
    return WorldCoord{
      -x,
      -y
    };
  }

  WorldCoord operator+=(const WorldCoord& other) {
    this->x += other.x;
    this->y += other.y;
    return *this;
  }

  WorldCoord operator-=(const WorldCoord& other) {
    this->x -= other.x;
    this->y -= other.y;
    return *this;
  }

  double hypot() const { return std::sqrt(x * x + y * y); }
  
  double dot(const WorldCoord& other) const {
    return x * other.x + y * other.y;
  }

  WorldCoord normalized() const {
    double n = hypot();
    return n > 0 ? WorldCoord{x / n, y / n} : WorldCoord{};
  }
};

inline WorldCoord operator+(const WorldCoord& lhs, const WorldCoord& rhs) {
  return WorldCoord{
    lhs.x + rhs.x,
    lhs.y + rhs.y
  };
}

inline WorldCoord operator-(const WorldCoord& lhs, const WorldCoord& rhs) {
  return lhs + -rhs;
}

// theta = 0 is to the right, rotates counterclockwise. in radians.
struct Pose {
  WorldCoord xy{};
  double theta{};
};

struct KinematicState {
  double position = 0;
  double velocity = 0;
};

struct KinematicConstraints {
  double maxSpeed = 0;
  double maxAccel = 0;
};
