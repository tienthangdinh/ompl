#include <iostream>
#include <ompl/base/spaces/DubinsStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>

// This namespace is a common convention in OMPL tutorials
namespace ob = ompl::base;
namespace og = ompl::geometric;

// A state validity checker that accounts for obstacles.
// This function checks if a given state (position and orientation) is within the obstacle.
bool isStateValid(const ob::State *state) {
    // We're working with a Dubins state space, which is a compound of a 2D position and a 1D orientation.
    const auto *dubinsState = state->as<ob::DubinsStateSpace::StateType>();

    // Get the X and Y coordinates of the state.
    double x = dubinsState->getX();
    double y = dubinsState->getY();

    // Define a square obstacle from (0.4, 0.4) to (0.6, 0.6).
    double obstacle_min_x = 0.4;
    double obstacle_max_x = 0.6;
    double obstacle_min_y = 0.4;
    double obstacle_max_y = 0.6;

    // Return true if the state is NOT in the obstacle, false otherwise.
    return !((x >= obstacle_min_x && x <= obstacle_max_x) &&
             (y >= obstacle_min_y && y <= obstacle_max_y));
}

void plan() {
    // 1. Create a Dubins state space. The parameter is the minimum turning radius.
    auto space(std::make_shared<ob::DubinsStateSpace>(0.1));

    // 2. Set the bounds of the state space from (0,0) to (1,1).
    ob::RealVectorBounds bounds(2);
    bounds.setLow(0);
    bounds.setHigh(1);
    space->setBounds(bounds);

    // 3. Create a SimpleSetup object, which simplifies the process.
    og::SimpleSetup ss(space);

    // 4. Set the state validity checker.
    ss.setStateValidityChecker(isStateValid);

    // 5. Define the start and goal states. Now we also need to specify a yaw (orientation).
    ob::ScopedState<> start(space);
    start->as<ob::DubinsStateSpace::StateType>()->setX(0.1);
    start->as<ob::DubinsStateSpace::StateType>()->setY(0.1);
    start->as<ob::DubinsStateSpace::StateType>()->setYaw(0.0); // Facing right

    ob::ScopedState<> goal(space);
    goal->as<ob::DubinsStateSpace::StateType>()->setX(0.9);
    goal->as<ob::DubinsStateSpace::StateType>()->setY(0.9);
    goal->as<ob::DubinsStateSpace::StateType>()->setYaw(0.0); // Facing right
    
    // Set the goal state and tolerance in one, simple call.
    ss.setGoalState(goal, 0.05);
    ss.setStartState(start);

    // 6. Set the planner to use (RRTConnect is often faster than RRT).
    auto planner(std::make_shared<og::RRTConnect>(ss.getSpaceInformation()));
    ss.setPlanner(planner);

    // 7. Attempt to solve the problem within 5 seconds.
    ob::PlannerStatus solved = ss.solve(5.0);

    // 8. Check if a solution was found.
    if (solved) {
        std::cout << "Found solution!" << std::endl;
        ss.simplifySolution();
        ss.getSolutionPath().printAsMatrix(std::cout);
    } else {
        std::cout << "No solution found" << std::endl;
    }
}

int main(int argc, char **argv) {
    std::cout << "Starting OMPL Dubins Path Planning Example..." << std::endl;
    plan();
    return 0;
}
