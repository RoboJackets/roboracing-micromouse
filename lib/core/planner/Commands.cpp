#include "Commands.h"

#include "actions/ControlActions.h"
#include "actions/EmptyAction.h"
#include "maze/Maze.h"
#include "robot/Robot.h"

// Transition function definitions
CommandGenerator::State CommandGenerator::on(Straight s, Move m) {
  if (m == Move::Forward) {
    return Straight{s.cells + 1};
  } else if (m == Move::Left) {
    push_cmd({
      Command::Type::Forward,
      s.cells
    });
    return Turning{Side::Left };
  } else if (m == Move::Right) {
    push_cmd({
      Command::Type::Forward,
      s.cells
    });
    return Turning{Side::Right};
  } else if (m == Move::Stop) {
    if (s.cells > 0) {
      push_cmd({
        Command::Type::Forward,
        s.cells
      });
    }
    push_cmd({
      Command::Type::Stop,
      0
    });
    return Straight{};
  } else if (m == Move::Back) {
    if (s.cells > 0) {
      push_cmd({
        Command::Type::Forward,
        s.cells
      });
    }
    push_cmd({
      Command::Type::InPlaceTurn,
      4
    });
    return Straight{1};
  } else if (m == Move::Continue) {
    if (s.cells > 0) {
      push_cmd({
        Command::Type::Forward,
        s.cells
      });
    }
    return Straight{};
  }
  return state;
}

CommandGenerator::State CommandGenerator::on(Turning s, Move m) {
  if (s.side == Side::Left) {
    if (m == Move::Forward) {
      push_cmd({
        Command::Type::SmoothTurn,
        -2
      });
      return Straight{1};
    } else if (m == Move::Left) {
      push_cmd({
        Command::Type::SmoothTurn,
        -2
      });
      push_cmd({
        Command::Type::Forward,
        0
      });
      return Turning{Side::Left };
    } else if (m == Move::Right) {
      push_cmd({
        Command::Type::SmoothTurn,
        -2
      });
      push_cmd({
        Command::Type::Forward,
        0
      });
      return Turning{Side::Right };
    } else if (m == Move::Stop) {
      push_cmd({
        Command::Type::SmoothTurn,
        -2
      });
      push_cmd({
        Command::Type::Forward,
        0
      });
      push_cmd({
        Command::Type::Stop,
        0
      });
      return Straight{};
    } else if (m == Move::Back) {
      push_cmd({
        Command::Type::SmoothTurn,
        -2
      });
      push_cmd({
        Command::Type::InPlaceTurn,
        4
      });
      return Straight{1};
    } else if (m == Move::Continue) {
      push_cmd({
        Command::Type::SmoothTurn,
        -2
      });
      return Straight{};
    }
  } else if (s.side == Side::Right) {
    if (m == Move::Forward) {
      push_cmd({
        Command::Type::SmoothTurn,
        2
      });
      return Straight{1};
    } else if (m == Move::Left) {
      push_cmd({
        Command::Type::SmoothTurn,
        2
      });
      push_cmd({
        Command::Type::Forward,
        0
      });
      return Turning{Side::Left };
    } else if (m == Move::Right) {
      push_cmd({
        Command::Type::SmoothTurn,
        2
      });
      push_cmd({
        Command::Type::Forward,
        0
      });
      return Turning{Side::Right };
    } else if (m == Move::Stop) {
      push_cmd({
        Command::Type::SmoothTurn,
        2
      });
      push_cmd({
        Command::Type::Forward,
        0
      });
      push_cmd({
        Command::Type::Stop,
        0
      });
      return Straight{};
    } else if (m == Move::Back) {
      push_cmd({
        Command::Type::SmoothTurn,
        2
      });
      push_cmd({
        Command::Type::InPlaceTurn,
        4
      });
      return Straight{1};
    } else if (m == Move::Continue) {
      push_cmd({
        Command::Type::SmoothTurn,
        2
      });
      return Straight{};
    }
  }
  return state;
}

void CommandTranslator::init(Cell c, WorldCoord xy, int octantAngle) {
  this->octantAngle = octantAngle;
  this->speed = 0;
  this->pose.xy = xy;
  this->pose.theta = M_PI / 2.0 - octantAngle * M_PI / 4.0;
  this->cell = c;
}

std::unique_ptr<Action> CommandTranslator::translate(const Command& c, Robot& r, const SpeedProfile& sp) {
  switch (c.type) {
    case Command::Type::Forward:
      return makeFwdAction(c.amt, r, sp);
    case Command::Type::SmoothTurn: {
      const Cell u = octantOffset(octantAngle);
      const WorldCoord center{CELL_SIZE_METERS * (cell.x + 0.5),
                              CELL_SIZE_METERS * (cell.y + 0.5)};
      const double runUp = (center - pose.xy).dot(WorldCoord{static_cast<double>(u.x), static_cast<double>(u.y)});
      if (runUp > CELL_SIZE_METERS / 2 - sp.entryOffset - 1e-3)
        return makeCurveAction(c.amt, r, sp);
      std::vector<std::unique_ptr<Action>> steps;
      steps.push_back(makeInPlaceTurnAction(c.amt, r, sp));
      steps.push_back(makeFwdAction(1, r, sp));
      return std::make_unique<SequentialAction>(std::move(steps));
    }
    case Command::Type::InPlaceTurn:
      return makeInPlaceTurnAction(c.amt, r, sp);
    case Command::Type::Stop: {
      const WorldCoord center{CELL_SIZE_METERS * (cell.x + 0.5),
                              CELL_SIZE_METERS * (cell.y + 0.5)};
      auto action = std::make_unique<ProfiledDriveAction>(pose.xy, center, speed, 0, sp.maxSpeed);
      pose.xy = center;
      speed = 0;
      return action;
    }
  }
  return std::make_unique<StopAction>();
}

std::unique_ptr<Action> CommandTranslator::makeFwdAction(int8_t amt, Robot &r, const SpeedProfile &sp) {
  if (amt == 0)
    return std::make_unique<EmptyAction>();

  const Cell v = octantOffset(octantAngle);
  const Cell nextCell{cell.x + v.x * amt, cell.y + v.y * amt};
  const WorldCoord nextPos{CELL_SIZE_METERS * (nextCell.x + 0.5 - 0.5 * v.x) + sp.entryOffset * v.x,
                           CELL_SIZE_METERS * (nextCell.y + 0.5 - 0.5 * v.y) + sp.entryOffset * v.y};

  std::unique_ptr<Action> action =
    std::make_unique<ProfiledDriveAction>(pose.xy, nextPos, speed, sp.driveFinalVelocity, sp.maxSpeed);

  // update translator state
  pose.xy = nextPos;
  speed = sp.driveFinalVelocity;
  cell = nextCell;

  return action;
}

std::unique_ptr<Action> CommandTranslator::makeCurveAction(int8_t amt, Robot& r, const SpeedProfile& sp) {
    const Cell u = octantOffset(octantAngle);
    octantAngle += amt;
    octantAngle = normalizeOctant(octantAngle);
    const Cell v = octantOffset(octantAngle);
    const Cell nextCell{cell.x + v.x, cell.y + v.y};


    const double nextTheta = M_PI / 2.0 - octantAngle * M_PI / 4.0;
    const WorldCoord nextPos{CELL_SIZE_METERS * (nextCell.x + 0.5 - 0.5 * v.x) + sp.entryOffset * v.x,
                             CELL_SIZE_METERS * (nextCell.y + 0.5 - 0.5 * v.y) + sp.entryOffset * v.y};

    const double radius = CELL_SIZE_METERS / 2 - sp.entryOffset;
    const Pose arcEnd{pose.xy + WorldCoord{radius * (u.x + v.x), radius * (u.y + v.y)}, nextTheta};

    std::vector<std::unique_ptr<Action>> steps;
    steps.push_back(std::make_unique<ProfiledCurveAction>(
      pose,
      arcEnd,
      speed,
      sp.curveFinalVelocity,
      sp.maxSpeed
    ));
    if (sp.entryOffset > 0)
      steps.push_back(std::make_unique<ProfiledDriveAction>(
        arcEnd.xy, nextPos, sp.curveFinalVelocity, sp.driveFinalVelocity, sp.maxSpeed));
    std::unique_ptr<Action> action = std::make_unique<SequentialAction>(std::move(steps));

    pose.xy = nextPos;
    pose.theta = nextTheta;
    speed = sp.entryOffset > 0 ? sp.driveFinalVelocity : sp.curveFinalVelocity;
    cell = nextCell;
  
    return action;
}

std::unique_ptr<Action> CommandTranslator::makeInPlaceTurnAction(int8_t amt, Robot& r, const SpeedProfile& sp) {
  const WorldCoord center{CELL_SIZE_METERS * (cell.x + 0.5),
                          CELL_SIZE_METERS * (cell.y + 0.5)};

  octantAngle = normalizeOctant(octantAngle + amt);
  const double targetTheta = M_PI / 2.0 - octantAngle * M_PI / 4.0;

  std::vector<std::unique_ptr<Action>> steps;
  steps.push_back(
    std::make_unique<ProfiledDriveAction>(pose.xy, center, speed, 0, sp.maxSpeed));
  steps.push_back(std::make_unique<ProfiledRotationAction>(targetTheta));

  pose.xy = center;
  pose.theta = targetTheta;
  speed = 0;

  return std::make_unique<SequentialAction>(std::move(steps));
}
