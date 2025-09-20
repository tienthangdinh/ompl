#include <iostream>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/ScopedState.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRT.h>

// This namespace is a common convention in OMPL tutorials
namespace ob = ompl::base; //ompl::base namespace
namespace og = ompl::geometric; //ompl::geometric namespace

// A simple state validity checker.
// This function checks if a given state is within the obstacle.
bool isStateValid(const ob::State *state) { //state of type ob::State

    const auto *r2state = state->as<ob::RealVectorStateSpace::StateType>(); //cast state to type ob::RealVectorStateSpace::StateType

    // Get the X and Y coordinates of the state
    double x = r2state->operator[](0);
    double y = r2state->operator[](1);

    // Define a square obstacle position ranging from (0.4, 0.4) to (0.6, 0.6)
    double obstacle_min_x = 0.4;
    double obstacle_max_x = 0.6;
    double obstacle_min_y = 0.4;
    double obstacle_max_y = 0.6;

    // Return true if the state is NOT in the obstacle, false otherwise.
    return !((x >= obstacle_min_x && x <= obstacle_max_x) &&
             (y >= obstacle_min_y && y <= obstacle_max_y));
}

void plan() {
    // 1. Create a 2D state space. The space is a continuous plane.
    auto space(std::make_shared<ob::RealVectorStateSpace>(2));

    // 2. Set the bounds of the state space from (0,0) to (1,1).
    ob::RealVectorBounds bounds(2);
    bounds.setLow(0);
    bounds.setHigh(1);
    space->setBounds(bounds);

    // 3. Create a SimpleSetup object, which simplifies the process.
    og::SimpleSetup ss(space);

    // 4. Set the state validity checker. This is how the planner knows about obstacles.
    ss.setStateValidityChecker(isStateValid);

    // 5. Define the start and goal states for the problem.
    ob::ScopedState<> start(space);
    // There is no random() method for this state type, otherwise start.random();
    // or start->as<ob::RealVectorStateSpace::StateType>()->values[0] = 0.1;
    start[0] = 0.1;
    start[1] = 0.1;

    ob::ScopedState<> goal(space);
    goal[0] = 0.9;
    goal[1] = 0.9;

    ss.setStartAndGoalStates(start, goal); //SimpleState set Start Start& Goal

    // 6. Set the planner to use (RRT is a good default).
    auto planner(std::make_shared<og::RRT>(ss.getSpaceInformation()));
    ss.setPlanner(planner); //set planner  using RRT

    // 7. Attempt to solve the problem within 5 seconds.
    ob::PlannerStatus solved = ss.solve(5.0); //SimpleState solve and save in PlannerStatus

    // 8. Check if a solution was found.
    if (solved) {
        std::cout << "Found solution:" << std::endl;
        // The `simplifySolution` method removes redundant waypoints from the path.
        ss.simplifySolution();
        // The `printAsMatrix` method prints the solution path as a series of coordinates.
        ss.getSolutionPath().printAsMatrix(std::cout);
    } else {
        std::cout << "No solution found" << std::endl;
    }
}

int main(int argc, char **argv) {
    std::cout << "Starting OMPL 2D Path Planning Example..." << std::endl;
    plan();
    return 0;
}
