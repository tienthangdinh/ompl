#include <iostream>
#include <ompl/base/spaces/SE3StateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>

// For clarity and convenience.
namespace ob = ompl::base;
namespace og = ompl::geometric;

// Our state validity checker to avoid 3D obstacles.
bool isStateValid(const ob::State *state) {
    // Cast the state to an SE(3) state.
    const auto *se3State = state->as<ob::SE3StateSpace::StateType>();

    // Get the x, y, and z coordinates from the state.
    double x = se3State->getX();
    double y = se3State->getY();
    double z = se3State->getZ();

    // Define fifteen cubic obstacles with distinct coordinates.
    // Obstacle 1: near the center
    if ((x >= 0.4 && x <= 0.6) && (y >= 0.4 && y <= 0.6) && (z >= 0.4 && z <= 0.6)) {
        return false;
    }
    // Obstacle 2: near the start state
    if ((x >= 0.2 && x <= 0.3) && (y >= 0.6 && y <= 0.8) && (z >= 0.2 && z <= 0.4)) {
        return false;
    }
    // Obstacle 3: a blockier one in the middle
    if ((x >= 0.5 && x <= 0.7) && (y >= 0.1 && y <= 0.3) && (z >= 0.5 && z <= 0.7)) {
        return false;
    }
    // Obstacle 4: high and to the right
    if ((x >= 0.7 && x <= 0.8) && (y >= 0.6 && y <= 0.7) && (z >= 0.2 && z <= 0.3)) {
        return false;
    }
    // Obstacle 5: low and to the left
    if ((x >= 0.2 && x <= 0.4) && (y >= 0.2 && y <= 0.4) && (z >= 0.7 && z <= 0.8)) {
        return false;
    }
    // Obstacle 6: near the top-left corner
    if ((x >= 0.1 && x <= 0.2) && (y >= 0.8 && y <= 0.9) && (z >= 0.5 && z <= 0.6)) {
        return false;
    }
    // Obstacle 7: near the bottom-right corner
    if ((x >= 0.8 && x <= 0.9) && (y >= 0.3 && y <= 0.5) && (z >= 0.1 && z <= 0.2)) {
        return false;
    }
    // Obstacle 8: near the front-left side
    if ((x >= 0.1 && x <= 0.3) && (y >= 0.1 && y <= 0.2) && (z >= 0.1 && z <= 0.2)) {
        return false;
    }
    // Obstacle 9: another one in the middle
    if ((x >= 0.3 && x <= 0.4) && (y >= 0.5 && y <= 0.6) && (z >= 0.5 && z <= 0.6)) {
        return false;
    }
    // Obstacle 10: a small one near the goal
    if ((x >= 0.8 && x <= 0.9) && (y >= 0.8 && y <= 0.9) && (z >= 0.7 && z <= 0.8)) {
        return false;
    }
    // Obstacle 11: a thin wall-like obstacle
    if ((x >= 0.45 && x <= 0.55) && (y >= 0.7 && y <= 0.9) && (z >= 0.3 && z <= 0.5)) {
        return false;
    }
    // Obstacle 12: another wall-like obstacle
    if ((x >= 0.6 && x <= 0.8) && (y >= 0.45 && y <= 0.55) && (z >= 0.7 && z <= 0.9)) {
        return false;
    }
    // Obstacle 13: a small block
    if ((x >= 0.1 && x <= 0.2) && (y >= 0.5 && y <= 0.6) && (z >= 0.1 && z <= 0.2)) {
        return false;
    }
    // Obstacle 14: another small block
    if ((x >= 0.8 && x <= 0.9) && (y >= 0.1 && y <= 0.2) && (z >= 0.8 && z <= 0.9)) {
        return false;
    }
    // Obstacle 15: a block in the front
    if ((x >= 0.3 && x <= 0.5) && (y >= 0.3 && y <= 0.5) && (z >= 0.1 && z <= 0.2)) {
        return false;
    }

    return true;
}

void plan() {
    // 1. Create a SE(3) state space for (x, y, z, orientation).
    auto space(std::make_shared<ob::SE3StateSpace>());

    // 2. Set the bounds for the x, y, and z coordinates.
    ob::RealVectorBounds bounds(3);
    bounds.setLow(0);
    bounds.setHigh(1);
    space->setBounds(bounds);

    // 3. Create a SimpleSetup object, which simplifies the process.
    og::SimpleSetup ss(space);

    // 4. Set the state validity checker.
    ss.setStateValidityChecker(isStateValid);

    // 5. Define the start and goal states, now in 3D.
    ob::ScopedState<> start(space);
    // Moved the start state to (0.05, 0.05, 0.05) to avoid Obstacle 8
    start->as<ob::SE3StateSpace::StateType>()->setX(0.05);
    start->as<ob::SE3StateSpace::StateType>()->setY(0.05);
    start->as<ob::SE3StateSpace::StateType>()->setZ(0.05);
    start->as<ob::SE3StateSpace::StateType>()->rotation().setIdentity();

    ob::ScopedState<> goal(space);
    goal->as<ob::SE3StateSpace::StateType>()->setX(0.9);
    goal->as<ob::SE3StateSpace::StateType>()->setY(0.9);
    goal->as<ob::SE3StateSpace::StateType>()->setZ(0.9);
    goal->as<ob::SE3StateSpace::StateType>()->rotation().setIdentity();

    // Set the start and goal states.
    ss.setStartState(start);
    ss.setGoalState(goal, 0.05);

    // 6. Set the planner to use (PRM).
    auto planner(std::make_shared<og::RRTConnect>(ss.getSpaceInformation()));
    ss.setPlanner(planner);

    // 7. Attempt to solve the problem within 5 seconds.
    ob::PlannerStatus solved = ss.solve(5.0);

    // 8. Print the solution if found.
    if (solved) {
        std::cout << "Found solution!" << std::endl;
        
        // Print obstacle coordinates for visualization.
        std::cout << "OBSTACLE 0.4 0.6 0.4 0.6 0.4 0.6" << std::endl;
        std::cout << "OBSTACLE 0.2 0.3 0.6 0.8 0.2 0.4" << std::endl;
        std::cout << "OBSTACLE 0.5 0.7 0.1 0.3 0.5 0.7" << std::endl;
        std::cout << "OBSTACLE 0.7 0.8 0.6 0.7 0.2 0.3" << std::endl;
        std::cout << "OBSTACLE 0.2 0.4 0.2 0.4 0.7 0.8" << std::endl;
        std::cout << "OBSTACLE 0.1 0.2 0.8 0.9 0.5 0.6" << std::endl;
        std::cout << "OBSTACLE 0.8 0.9 0.3 0.5 0.1 0.2" << std::endl;
        std::cout << "OBSTACLE 0.1 0.3 0.1 0.2 0.1 0.2" << std::endl;
        std::cout << "OBSTACLE 0.3 0.4 0.5 0.6 0.5 0.6" << std::endl;
        std::cout << "OBSTACLE 0.8 0.9 0.8 0.9 0.7 0.8" << std::endl;
        std::cout << "OBSTACLE 0.45 0.55 0.7 0.9 0.3 0.5" << std::endl;
        std::cout << "OBSTACLE 0.6 0.8 0.45 0.55 0.7 0.9" << std::endl;
        std::cout << "OBSTACLE 0.1 0.2 0.5 0.6 0.1 0.2" << std::endl;
        std::cout << "OBSTACLE 0.8 0.9 0.1 0.2 0.8 0.9" << std::endl;
        std::cout << "OBSTACLE 0.3 0.5 0.3 0.5 0.1 0.2" << std::endl;


        // Print the path data with a clear start and end marker for easy parsing.
        std::cout << "PATH_START" << std::endl;
        ss.getSolutionPath().printAsMatrix(std::cout);
        std::cout << "PATH_END" << std::endl;
    } else {
        std::cout << "No solution found" << std::endl;
    }
}

int main(int argc, char **argv) {
    std::cout << "Starting OMPL SE(3) Path Planning Example..." << std::endl;
    plan();
    return 0;
}
