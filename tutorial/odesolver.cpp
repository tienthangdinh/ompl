#include <ompl/base/spaces/SE2StateSpace.h>
#include <ompl/control/spaces/RealVectorControlSpace.h>
#include <ompl/control/ODESolver.h>
#include <ompl/control/SpaceInformation.h>
#include <ompl/control/planners/rrt/RRT.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/base/ProblemDefinition.h>
#include <iostream>
#include <memory>
#include <cmath>

// For clarity and convenience.
namespace ob = ompl::base;
namespace oc = ompl::control;

// A simple function to define a circular obstacle in a 2D space.
bool isStateValid(const ob::State* state)
{
    const auto* se2_state = state->as<ob::SE2StateSpace::StateType>();
    const double x = se2_state->getX();
    const double y = se2_state->getY();

    // Circular obstacle at (0.5, 0.5) with radius 0.2
    double dx = x - 0.5;
    double dy = y - 0.5;
    return (std::sqrt(dx * dx + dy * dy) > 0.2);
}

// The ODE for the simple car-like system as described in the tutorial.
void SimpleCarODE(const oc::ODESolver::StateType& q, const oc::Control* c, oc::ODESolver::StateType& qdot)
{
    // Retrieve control values: velocity and steering angle.
    const double* u = c->as<oc::RealVectorControlSpace::ControlType>()->values;
    const double velocity = u[0];
    const double steeringAngle = u[1];

    // Retrieve the current orientation (theta) of the car.
    // The SE(2) state is mapped as: [x, y, theta]
    const double theta = q[2];

    // Ensure qdot is the same size as q and zero out all values.
    qdot.resize(q.size(), 0);

    qdot[0] = velocity * cos(theta);            // x-dot
    qdot[1] = velocity * sin(theta);            // y-dot
    qdot[2] = velocity * tan(steeringAngle);    // theta-dot
}

// A post-propagation callback to ensure the orientation stays within bounds.
void postPropagate(const ob::State* /*state*/, const oc::Control* /*control*/, const double /*duration*/, ob::State* result)
{
    // Get the SE2 state type from the result
    auto* se2_state = result->as<ob::SE2StateSpace::StateType>();
    // The orientation (yaw) is the third element of the state
    se2_state->setYaw(fmod(se2_state->getYaw(), 2.0 * M_PI));
}

int main()
{
    // 1. Define the State Space and Control Space
    auto space(std::make_shared<ob::SE2StateSpace>());
    auto cspace(std::make_shared<oc::RealVectorControlSpace>(space, 2)); // 2 controls: velocity and steering angle

    // Set the bounds for the state space
    ob::RealVectorBounds bounds(2);
    bounds.setLow(0);
    bounds.setHigh(1);
    space->setBounds(bounds);

    // Set the bounds for the control space:
    // velocity: [0, 1]
    // steering angle: [-pi/2, pi/2]
    ob::RealVectorBounds cbounds(2);
    cbounds.setLow(0, 0.0);
    cbounds.setHigh(0, 1.0);
    cbounds.setLow(1, -M_PI_2);
    cbounds.setHigh(1, M_PI_2);
    cspace->setBounds(cbounds);

    // 2. Create the SpaceInformation for control
    auto si(std::make_shared<oc::SpaceInformation>(space, cspace));
    si->setStateValidityChecker(isStateValid);

    // 3. Setup the ODE solver and State Propagator
    // CRITICAL FIX: The state propagator MUST be set BEFORE calling si->setup().
    oc::ODESolverPtr odeSolver(new oc::ODEBasicSolver<>(si, &SimpleCarODE));
    si->setStatePropagator(oc::ODESolver::getStatePropagator(odeSolver, &postPropagate));

    si->setup(); // This now correctly uses the custom propagator

    // 4. Define the Planning Problem
    ob::ScopedState<> start(space);
    start->as<ob::SE2StateSpace::StateType>()->setXY(0.0, 0.0);
    start->as<ob::SE2StateSpace::StateType>()->setYaw(0.0);

    ob::ScopedState<> goal(space);
    goal->as<ob::SE2StateSpace::StateType>()->setXY(1.0, 1.0);
    goal->as<ob::SE2StateSpace::StateType>()->setYaw(0.0);

    auto pdef(std::make_shared<ob::ProblemDefinition>(si));
    pdef->setStartAndGoalStates(start, goal);

    // 5. Select and Run the Planner
    auto planner(std::make_shared<oc::RRT>(si)); //CONTROL PLANNER
    planner->setProblemDefinition(pdef);
    planner->setup();

    ob::PlannerStatus solved = planner->ob::Planner::solve(30.0); // 30 second timeout

    // 6. Output the Result
    if (solved)
    {
        std::cout << "Found a solution!" << std::endl;
        ob::PathPtr path = pdef->getSolutionPath();
        
        // Cast to the correct path type for control-based planners
        auto control_path = std::dynamic_pointer_cast<ompl::control::PathControl>(path);
        
        if (control_path)
        {
            // The ODESolver produces a path with states and controls.
            // We can now work with this path safely.
            std::cout << "PATH_START" << std::endl;
            for (std::size_t i = 0; i < control_path->getStateCount(); ++i)
            {
                const auto* state = control_path->getState(i)->as<ob::SE2StateSpace::StateType>();
                std::cout << state->getX() << " " << state->getY() << " " << state->getYaw() << std::endl;
            }
            std::cout << "PATH_END" << std::endl;
        }
    }
    else
    {
        std::cout << "No solution found." << std::endl;
    }

    return 0;
}
