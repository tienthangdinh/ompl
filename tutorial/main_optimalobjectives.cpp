#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/base/objectives/StateCostIntegralObjective.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/OptimizationObjective.h>
#include <iostream>
#include <memory>
#include <cmath>

// For clarity and convenience.
namespace ob = ompl::base;
namespace og = ompl::geometric;

// A simple function to define a circular obstacle in a 2D space.
// We use a simple 2D state space for this example to focus on the objectives.
bool isStateValid(const ob::State* state)
{
    const auto* real_state = state->as<ob::RealVectorStateSpace::StateType>();
    const double x = (*real_state)[0];
    const double y = (*real_state)[1];

    // Circular obstacle at (0.5, 0.5) with radius 0.2
    double dx = x - 0.5;
    double dy = y - 0.5;
    return (std::sqrt(dx * dx + dy * dy) > 0.2);
}

// Custom objective to maximize clearance from obstacles.
// Inherits from StateCostIntegralObjective because the total cost is
// a sum of costs at each state.
class ClearanceObjective : public ob::StateCostIntegralObjective
{
public:
    ClearanceObjective(const ob::SpaceInformationPtr& si) :
        ob::StateCostIntegralObjective(si, true)
    {
    }
 
    ob::Cost stateCost(const ob::State* s) const override
    {
        // Get the state's clearance from the nearest obstacle.
        double clearance = si_->getStateValidityChecker()->clearance(s);

        // We want to maximize clearance, but the objective minimizes cost.
        // The cost should be small when clearance is large.
        // The reciprocal of clearance is a good metric.
        // We add a small epsilon to avoid division by zero.
        return ob::Cost(1.0 / (clearance + 1e-3));
    }
};

// Function to create a balanced multi-objective.
// This function uses the concise operator overloading syntax.
ob::OptimizationObjectivePtr getBalancedObjective(const ob::SpaceInformationPtr& si)
{
    // A standard objective to minimize path length.
    ob::OptimizationObjectivePtr lengthObj(new ob::PathLengthOptimizationObjective(si));

    // Our custom objective to maximize clearance.
    ob::OptimizationObjectivePtr clearObj(new ClearanceObjective(si));
 
    // Combine them with weights: length is 10x more important than clearance.
    return 10.0 * lengthObj + clearObj;
}

void plan(ob::OptimizationObjectivePtr objective, const std::string& title)
{
    std::cout << "\n--- Running with " << title << " ---" << std::endl;
    
    // 1. Define the State Space
    auto space(std::make_shared<ob::RealVectorStateSpace>(2));
    ob::RealVectorBounds bounds(2);
    bounds.setLow(0);
    bounds.setHigh(1);
    space->setBounds(bounds);
    
    // 2. Create the SimpleSetup object
    og::SimpleSetup ss(space);
    ss.setStateValidityChecker(isStateValid);
    ss.setOptimizationObjective(objective);

    // 3. Define the start and goal states
    ob::ScopedState<> start(space);
    start->as<ob::RealVectorStateSpace::StateType>()->values[0] = 0.0;
    start->as<ob::RealVectorStateSpace::StateType>()->values[1] = 0.0;
    
    ob::ScopedState<> goal(space);
    goal->as<ob::RealVectorStateSpace::StateType>()->values[0] = 1.0;
    goal->as<ob::RealVectorStateSpace::StateType>()->values[1] = 1.0;
    
    ss.setStartAndGoalStates(start, goal);

    // 4. Set the planner (RRTstar is a good choice for optimization)
    auto planner(std::make_shared<og::RRTstar>(ss.getSpaceInformation()));
    ss.setPlanner(planner);

    // 5. Attempt to solve the problem
    ob::PlannerStatus solved = ss.solve(10.0);

    // 6. Print the result
    if (solved)
    {
        std::cout << "Found a solution!" << std::endl;
        ss.simplifySolution();
        std::cout << "Solution Path (" << ss.getSolutionPath().length() << " length, " 
                  << ss.getSolutionPath().getStateCount() << " states):" << std::endl;
        std::cout << "PATH_START" << std::endl;
        ss.getSolutionPath().printAsMatrix(std::cout);
        std::cout << "PATH_END" << std::endl;
    }
    else
    {
        std::cout << "No solution found." << std::endl;
    }
}

int main()
{
    // Scenario 1: Path Length Objective
    // OMPL's default objective is to minimize path length.
    // We explicitly set it here for clarity.
    auto si_length(std::make_shared<ob::SpaceInformation>(std::make_shared<ob::RealVectorStateSpace>(2)));
    ob::OptimizationObjectivePtr lengthObjective(new ob::PathLengthOptimizationObjective(si_length));
    plan(lengthObjective, "Path Length Objective");

    // Scenario 2: Clearance Objective
    // The planner will find a path that stays as far from the obstacle as possible.
    auto si_clearance(std::make_shared<ob::SpaceInformation>(std::make_shared<ob::RealVectorStateSpace>(2)));
    ob::OptimizationObjectivePtr clearanceObjective(new ClearanceObjective(si_clearance));
    //plan(clearanceObjective, "Clearance Objective");

    // Scenario 3: Balanced Multi-Objective
    // The planner will find a path that balances between length and clearance.
    auto si_balanced(std::make_shared<ob::SpaceInformation>(std::make_shared<ob::RealVectorStateSpace>(2)));
    ob::OptimizationObjectivePtr balancedObjective = getBalancedObjective(si_balanced);
    //plan(balancedObjective, "Balanced Multi-Objective");

    return 0;
}
