#include <iostream>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/goals/GoalState.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/geometric/PathGeometric.h>

// For clarity and convenience.
namespace ob = ompl::base;
namespace og = ompl::geometric;

// Our collision checker, adapted from the tutorial.
class ValidityChecker : public ob::StateValidityChecker
{
public:
    ValidityChecker(const ob::SpaceInformationPtr& si) :
        ob::StateValidityChecker(si) {}

    // Returns whether the given state's position overlaps the circular obstacle
    bool isValid(const ob::State* state) const
    {
        return this->clearance(state) > 0.0;
    }

    // Returns the distance from the given state's position to the
    // boundary of the circular obstacle.
    double clearance(const ob::State* state) const
    {
        // We know we're working with a RealVectorStateSpace in this
        // example, so we downcast state into the specific type.
        const ob::RealVectorStateSpace::StateType* state2D =
            state->as<ob::RealVectorStateSpace::StateType>();

        // Extract the robot's (x,y) position from its state
        double x = state2D->values[0];
        double y = state2D->values[1];

        // Distance formula between two points, offset by the circle's radius
        return sqrt((x-0.5)*(x-0.5) + (y-0.5)*(y-0.5)) - 0.25;
    }
};

// Returns a structure representing the optimization objective.
// This method returns an objective which attempts to minimize the path length.
ob::OptimizationObjectivePtr getPathLengthObjective(const ob::SpaceInformationPtr& si)
{
    return ob::OptimizationObjectivePtr(new ob::PathLengthOptimizationObjective(si));
}

void plan() {
    // 1. Construct the state space, a subset of R^2.
    ob::StateSpacePtr space(new ob::RealVectorStateSpace(2));

    // 2. Set the bounds of space to be in [0,1].
    space->as<ob::RealVectorStateSpace>()->setBounds(0.0, 1.0);

    // 3. Construct a space information instance.
    ob::SpaceInformationPtr si(new ob::SpaceInformation(space));

    // 4. Set the state validity checker.
    si->setStateValidityChecker(ob::StateValidityCheckerPtr(new ValidityChecker(si)));

    // 5. Setup the space information object.
    si->setup();

    // 6. Define start and goal states.
    ob::ScopedState<> start(space);
    start->as<ob::RealVectorStateSpace::StateType>()->values[0] = 0.0;
    start->as<ob::RealVectorStateSpace::StateType>()->values[1] = 0.0;
 
    ob::ScopedState<> goal(space);
    goal->as<ob::RealVectorStateSpace::StateType>()->values[0] = 1.0;
    goal->as<ob::RealVectorStateSpace::StateType>()->values[1] = 1.0;

    // 7. Create a problem definition instance.
    ob::ProblemDefinitionPtr pdef(new ob::ProblemDefinition(si));

    // 8. Set the start and goal states.
    pdef->setStartAndGoalStates(start, goal);

    // 9. Set the optimization objective.
    pdef->setOptimizationObjective(getPathLengthObjective(si));
    
    // 10. Construct our optimizing planner using the RRTstar algorithm.
    ob::PlannerPtr optimizingPlanner(new og::RRTstar(si));

    // 11. Set the problem instance for the planner.
    optimizingPlanner->setProblemDefinition(pdef);
    optimizingPlanner->setup();

    // 12. Attempt to solve for 1 second.
    ob::PlannerStatus solved = optimizingPlanner->solve(1.0);

    // 13. Print the solution if found.
    if (solved) {
        std::cout << "Found an optimal solution!" << std::endl;
        std::cout << "OBSTACLE 0.5 0.5 0.25" << std::endl;
        std::cout << "PATH_START" << std::endl;
        
        // Correct way to get the geometric path and print it as a matrix.
        og::PathGeometric geometric_path = dynamic_cast<og::PathGeometric&>(*pdef->getSolutionPath());
        geometric_path.printAsMatrix(std::cout);

        std::cout << "PATH_END" << std::endl;
    } else {
        std::cout << "No solution found" << std::endl;
    }
}

int main(int argc, char **argv) {
    std::cout << "Starting OMPL Optimal Path Planning Example..." << std::endl;
    plan();
    return 0;
}
