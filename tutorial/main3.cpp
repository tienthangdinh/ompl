#include <iostream>
#include <ompl/base/spaces/SE2StateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>

// For clarity and convenience.
namespace ob = ompl::base;
namespace og = ompl::geometric;

// Our state validity checker to avoid obstacles.
bool isStateValid(const ob::State *state) {
    // We are now working with an SE(2) state space.
    const auto *se2State = state->as<ob::SE2StateSpace::StateType>();

    // Get the x and y coordinates from the state.
    double x = se2State->getX();
    double y = se2State->getY();

    // Define a square obstacle from (0.4, 0.4) to (0.6, 0.6).
    double obstacle_min_x = 0.4;
    double obstacle_max_x = 0.6;
    double obstacle_min_y = 0.4;
    double obstacle_max_y = 0.6;

    // Return true if the state is NOT in the obstacle.
    return !((x >= obstacle_min_x && x <= obstacle_max_x) &&
             (y >= obstacle_min_y && y <= obstacle_max_y));
}

void plan() {
    // 1. Create a SE(2) state space for (x, y, yaw).
    auto space(std::make_shared<ob::SE2StateSpace>());

    // 2. Set the bounds for the x and y coordinates.
    ob::RealVectorBounds bounds(2);
    bounds.setLow(0);
    bounds.setHigh(1);
    space->setBounds(bounds);

    // 3. Create a SimpleSetup object, which simplifies the process.
    og::SimpleSetup ss(space);

    // 4. Set the state validity checker.
    ss.setStateValidityChecker(isStateValid);

    // 5. Define the start and goal states, now including yaw.
    ob::ScopedState<> start(space);
    start->as<ob::SE2StateSpace::StateType>()->setX(0.1);
    start->as<ob::SE2StateSpace::StateType>()->setY(0.1);
    start->as<ob::SE2StateSpace::StateType>()->setYaw(0.0); // Facing right

    ob::ScopedState<> goal(space);
    goal->as<ob::SE2StateSpace::StateType>()->setX(0.9);
    goal->as<ob::SE2StateSpace::StateType>()->setY(0.9);
    goal->as<ob::SE2StateSpace::StateType>()->setYaw(0.0); // Facing right

    // Set the start and goal states.
    ss.setStartState(start);
    ss.setGoalState(goal, 0.05);

    // 6. Set the planner to use (RRTConnect).
    auto planner(std::make_shared<og::RRTConnect>(ss.getSpaceInformation()));
    ss.setPlanner(planner);

    // 7. Attempt to solve the problem within 5 seconds.
    ob::PlannerStatus solved = ss.solve(5.0);

    // 8. Print the solution if found.
    if (solved) {
        std::cout << "Found solution!" << std::endl;
        
        // Print obstacle coordinates for visualization.
        std::cout << "OBSTACLE 0.4 0.6 0.4 0.6" << std::endl;

        // Print the path data with a clear start and end marker for easy parsing.
        std::cout << "PATH_START" << std::endl;
        ss.getSolutionPath().printAsMatrix(std::cout);
        std::cout << "PATH_END" << std::endl;
    } else {
        std::cout << "No solution found" << std::endl;
    }
}

int main(int argc, char **argv) {
    std::cout << "Starting OMPL SE(2) Path Planning Example..." << std::endl;
    plan();
    return 0;
}
