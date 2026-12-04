#include "StateMachine.h"

#include "actions/ControlActions.h"
#include "robot/Robot.h"

void StateMachine::init(Robot &r) {
  r.map.markKnown(Cell{0, 0});
  for (int i = 0; i < CENTER_GOALS.count; ++i)
    r.map.markKnown(CENTER_GOALS.cells[i]);
  r.map.addBorderWalls();

  currentState = GoalState::GOAL_SEARCH;
  phase = phaseFor(currentState);
  translator.init(Cell{0, 0}, START_XY, 0);
  r.init();
  a->begin(r);
}

void StateMachine::initTest(Robot &r, const std::vector<Move> &moves,
                            bool fast) {
  testMoves = moves;
  testIndex = 0;
  testFast = fast;

  currentState = GoalState::TEST;
  phase = phaseFor(currentState);
  translator.init(Cell{0, 0}, START_XY, 0);
  r.init();
  a->begin(r);
}

void StateMachine::initDiagonalTest(Robot &r, int cells, double maxSpeed) {
  testMoves.clear();
  testIndex = 0;
  testFast = false;

  currentState = GoalState::TEST;
  phase = phaseFor(currentState);

  const double distance = cells * CELL_SIZE_METERS / std::sqrt(2.0);
  const WorldCoord origin = DIAGONAL_START.xy;
  const WorldCoord target =
      origin + WorldCoord{distance * std::cos(DIAGONAL_START.theta),
                          distance * std::sin(DIAGONAL_START.theta)};
  act = SequentialAction::make(
      DelayAction(3), DiagonalStartupAction{},
      ProfiledDriveActionDiagonal{origin, target, 0, 0, maxSpeed});
  a = &act;
  r.init();
  a->begin(r);
}

void StateMachine::switchState(GoalState state, Robot &r) {
  if (currentState == state) {
    return;
  }
  if (a && !a->completed()) {
    a->cancel();
  }
  r.map.allowUpdates(false);
  phase = phaseFor(state);
  parked = false;

  switch (state) {
  case GoalState::FAST_PATH:
    startup = makeStartup();
    translator.init(Cell{0, 0}, START_XY, 0);
    a = &startup;
    a->begin(r);
    r.driveDuty(0, 0);
    break;
  case GoalState::NONE:
    a = &empty;
    a->begin(r);
    break;
  case GoalState::GOAL_SEARCH:
    break;
  case GoalState::TEST:
    break;
  case GoalState::RETURN:
    break;
  }
  currentState = state;
}

void StateMachine::updateState(Cell at, Robot &r) {
  switch (currentState) {
  case GoalState::GOAL_SEARCH:
    if (atGoal(at, *phase.goal))
      switchState(GoalState::RETURN, r);
    break;
  case GoalState::RETURN:
    if (atGoal(at, *phase.goal))
      switchState(GoalState::FAST_PATH, r);
    break;
  case GoalState::FAST_PATH:
    if (atGoal(at, *phase.goal))
      switchState(GoalState::RETURN, r);
    break;
  case GoalState::TEST:
    if (testIndex >= testMoves.size())
      switchState(GoalState::NONE, r);
    break;
  case GoalState::NONE:
    break;
  }
}

void StateMachine::tick(Robot &r) {
  r.update();

  const Pose pose = r.getWorldCoord();
  const Cell at = translator.cell;
  const Dir facing = dirOf(pose.theta);

if (a->completed()) {
    a->end(r);
    Action *prev = a;

    const bool exploring = currentState == GoalState::GOAL_SEARCH ||
                           currentState == GoalState::RETURN;
    if (exploring && atGoal(at, *phase.goal) && !parked) {
      parked = true;
      std::vector<std::unique_ptr<Action>> steps;
      steps.push_back(std::make_unique<DeferredCommandAction>(
          Command{Command::Type::InPlaceTurn, 0}, translator, EXPLORE_SPEED));
      act = SequentialAction(std::move(steps));
      a = &act;
      a->begin(r);
      a->run(r);
      return;
    }

    updateState(at, r);

    // hacky fix to allow the fastpath startup to run:
    if (a != prev) {
      a->run(r);
      return;
    }

    if (currentState == GoalState::NONE) {
      r.driveDuty(0, 0);
      return;
    }

    r.map.allowUpdates(phase.mapping);
    r.observe(at);

    if (currentState == GoalState::TEST && testFast) {
      r.io.printf("[test_fast]\n");
      translator.octantAngle = 2 * static_cast<int>(facing);
      act = movesToAction(testMoves, FAST_SPEED);
      testIndex = testMoves.size();
    } else if (currentState == GoalState::TEST) {
      Move move = testMoves[testIndex++];
      r.io.printf("[test_explore] move: %d\n", move);
      std::vector<Move> moves = {move, Move::Continue};
      act = movesToAction(moves, EXPLORE_SPEED);
    } else if (currentState == GoalState::FAST_PATH) {
      r.io.printf("[fast_path]\n");
      translator.octantAngle = 2 * static_cast<int>(facing); // octants
      act = movesToAction(planFastRoute(r.map, *phase.goal, at, facing),
                          FAST_SPEED);
    } else {
      Move move = exploreStep(r.map, at, facing, *phase.goal, phase.reach(),
                              phase.fastSpeed);
      r.io.printf("[explore] move: %d\n", move);
      std::vector<Move> moves = {move, Move::Continue};
      act = movesToAction(moves, EXPLORE_SPEED);
    }

    a = &act;
    a->begin(r);
  }
  a->run(r);
}

SequentialAction StateMachine::movesToAction(const std::vector<Move> &moves,
                                             const SpeedProfile speed) {
  const std::vector<Command> commands = CommandGenerator{}.exec(moves);
  std::vector<std::unique_ptr<Action>> steps;
  for (size_t i = 0; i < commands.size(); ++i) {
    steps.push_back(
        std::make_unique<DeferredCommandAction>(commands[i], translator, speed));
  }
  return SequentialAction(std::move(steps));
}

void StateMachine::runFastPath(Robot &r, const std::vector<Move> &moves) {
  act = movesToAction(moves, FAST_SPEED);
  a = &act;
  a->begin(r);
}
