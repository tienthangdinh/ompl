#include <ompl/base/spaces/SE2StateSpace.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/StateSpace.h>
#include <ompl/multilevel/planners/qrrt/QRRT.h>
#include <ompl/geometric/PathGeometric.h>
#include <iostream>
#include <boost/math/constants/constants.hpp>
#include <memory>

// For clarity and convenience.
using namespace ompl::base;

// Path Planning on fiber bundle SE2 -> R2

// A simple function to define a circular obstacle in a 2D space.
bool boxConstraint(const double values[])
{
    const double &x = values[0] - 0.5;
    const double &y = values[1] - 0.5;
    double pos_cnstr = sqrt(x * x + y * y);
    return (pos_cnstr > 0.2);
}

// Validity checker for the full SE(2) space.
bool isStateValid_SE2(const State *state)
{
    const auto *SE2state = state->as<SE2StateSpace::StateType>();
    const auto *R2 = SE2state->as<RealVectorStateSpace::StateType>(0);
    const auto *SO2 = SE2state->as<SO2StateSpace::StateType>(1);
    // Check for both the circular obstacle and a yaw constraint
    return boxConstraint(R2->values) && (SO2->value < boost::math::constants::pi<double>() / 2.0);
}

// Validity checker for the simplified R(2) space.
bool isStateValid_R2(const State *state)
{
    const auto *R2 = state->as<RealVectorStateSpace::StateType>();
    // Only check for the circular obstacle
    return boxConstraint(R2->values);
}

int main()
{
    // Setup the SE(2) state space
    auto SE2(std::make_shared<SE2StateSpace>());
    RealVectorBounds bounds(2);
    bounds.setLow(0);
    bounds.setHigh(1);
    SE2->setBounds(bounds);
    SpaceInformationPtr si_SE2(std::make_shared<SpaceInformation>(SE2));
    si_SE2->setStateValidityChecker(isStateValid_SE2);

    // Setup the Quotient-Space R(2)
    auto R2(std::make_shared<RealVectorStateSpace>(2));
    R2->setBounds(0, 1);
    SpaceInformationPtr si_R2(std::make_shared<SpaceInformation>(R2));
    si_R2->setStateValidityChecker(isStateValid_R2);

    // Create a vector of space information pointers
    std::vector<SpaceInformationPtr> si_vec;
    si_vec.push_back(si_R2);
    si_vec.push_back(si_SE2);

    // Define Planning Problem
    using SE2State = ScopedState<SE2StateSpace>;
    SE2State start_SE2(SE2);
    SE2State goal_SE2(SE2);
    start_SE2->setXY(0, 0);
    start_SE2->setYaw(0);
    goal_SE2->setXY(1, 1);
    goal_SE2->setYaw(0);

    ProblemDefinitionPtr pdef = std::make_shared<ProblemDefinition>(si_SE2);
    pdef->setStartAndGoalStates(start_SE2, goal_SE2);

    // Setup Planner using vector of spaceinformationptr
    auto planner = std::make_shared<ompl::multilevel::QRRT>(si_vec);
    planner->setProblemDefinition(pdef);
    planner->setup();

    // Solve the problem
    PlannerStatus solved = planner->Planner::solve(1.0);

    // Output obstacle information
    std::cout << "OBSTACLE_RADIUS 0.2" << std::endl;
    std::cout << "OBSTACLE_CENTER 0.5 0.5" << std::endl;

    if (solved)
    {
        std::cout << "Found a solution!" << std::endl;
        
        // Retrieve the final solution path from the top-level problem definition
        PathPtr bundle_path = pdef->getSolutionPath();
        
        if (bundle_path)
        {
            // Cast the base path pointer to a geometric path pointer
            auto pathSE2 = std::dynamic_pointer_cast<ompl::geometric::PathGeometric>(bundle_path);
            if (pathSE2)
            {
                // Create a completely new, independent copy of the path.
                // This ensures we are not working with a corrupted pointer.
                ompl::geometric::PathGeometric safe_path = *pathSE2;
                
                // Now we can interpolate and iterate over the safe path.
                safe_path.interpolate();

                // Print the simplified R^2 path
                std::cout << "R2_PATH_START" << std::endl;
                for (const auto& state : safe_path.getStates()) {
                    const auto* SE2_state = state->as<SE2StateSpace::StateType>();
                    std::cout << SE2_state->getX() << " " << SE2_state->getY() << std::endl;
                }
                std::cout << "R2_PATH_END" << std::endl;

                // Print the full SE(2) path
                std::cout << "SE2_PATH_START" << std::endl;
                for (const auto& state : safe_path.getStates()) {
                    const auto* SE2_state = state->as<SE2StateSpace::StateType>();
                    std::cout << SE2_state->getX() << " " << SE2_state->getY() << " " << SE2_state->getYaw() << std::endl;
                }
                std::cout << "SE2_PATH_END" << std::endl;
            }
            else {
                OMPL_WARN("Failed to cast solution path to geometric path.");
            }
        }
        else {
            OMPL_WARN("Bundle path is null.");
        }
    }
    else
    {
        OMPL_WARN("No solution found!");
    }
    return 0;
}
