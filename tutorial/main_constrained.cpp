#include <iostream>
#include <memory>

#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/spaces/constraint/ProjectedStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/util/Console.h>
#include <ompl/base/ConstrainedSpaceInformation.h> 

// For clarity and convenience.
namespace ob = ompl::base;
namespace og = ompl::geometric;

// The tutorial uses Eigen for vector and matrix operations.
#include <Eigen/Dense>

// This custom constraint class defines the surface of a unit sphere.
class Sphere : public ob::Constraint
{
public:
    // The constructor takes the ambient space dimension (3) and the
    // co-dimension of the manifold (1), as the constraint outputs one value.
    Sphere() : ob::Constraint(3, 1) {}

    // The core constraint function. It takes a state 'x' from the ambient
    // space and outputs the result in 'out'. The function for a sphere is
    // f(q) = ||q|| - 1.
    void function(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::Ref<Eigen::VectorXd> out) const override
    {
        out[0] = x.norm() - 1;
    }

    // It is highly recommended to provide an analytic Jacobian for better performance.
    void jacobian(const Eigen::Ref<const Eigen::VectorXd> &x, Eigen::Ref<Eigen::MatrixXd> out) const override
    {
        out = x.transpose().normalized();
    }
};

// Our state validity checker for the constrained space.
bool obstacle(const ob::State *state)
{
    // Cast the state to the constrained state type to access its data.
    const Eigen::Map<Eigen::VectorXd> &x = *state->as<ob::ConstrainedStateSpace::StateType>();

    // This obstacle is a narrow band around the equator with a hole.
    if (-0.1 < x[2] && x[2] < 0.1)
    {
        if (-0.05 < x[0] && x[0] < 0.05)
            return x[1] < 0;

        return false;
    }
    return true;
}

void plan()
{
    // 1. Define the Ambient State Space (R^3)
    auto ambient_space = std::make_shared<ob::RealVectorStateSpace>(3);
    ob::RealVectorBounds bounds(3);
    bounds.setLow(-2);
    bounds.setHigh(2);
    ambient_space->setBounds(bounds);

    // 2. Create an instance of our Sphere constraint.
    auto constraint = std::make_shared<Sphere>();

    // 3. Define the Constrained State Space
    // ProjectedStateSpace combines the ambient space and the constraint.
    auto constrained_space = std::make_shared<ob::ProjectedStateSpace>(ambient_space, constraint);

    // 4. Create the Space Information for the constrained space.
    auto constrained_si = std::make_shared<ob::ConstrainedSpaceInformation>(constrained_space);

    // 5. Setup the problem using SimpleSetup.
    auto ss = std::make_shared<og::SimpleSetup>(constrained_si);
    ss->setStateValidityChecker(obstacle);

    // 6. Define start and goal states (south and north poles).
    // These states must satisfy the constraint (be on the sphere).
    Eigen::VectorXd sv(3), gv(3);
    sv << 0, 0, -1;
    gv << 0, 0, 1;

    ob::ScopedState<> start(constrained_space);
    ob::ScopedState<> goal(constrained_space);

    // Copy the vectors into the states.
    start->as<ob::ConstrainedStateSpace::StateType>()->copy(sv);
    goal->as<ob::ConstrainedStateSpace::StateType>()->copy(gv);

    ss->setStartAndGoalStates(start, goal);
    // 7. Choose a planner (PRM in this case).
    auto planner = std::make_shared<og::PRM>(constrained_si);
    ss->setPlanner(planner);

    // 8. Solve the problem for 5 seconds.
    ss->setup();
    ob::PlannerStatus solved = ss->solve(5.0);

    // 9. If a solution is found, process and print the path.
    if (solved)
    {
        //ss->simplifySolution(5.0);
        auto path = ss->getSolutionPath();
        path.interpolate();
        
        std::cout << "Found a solution!" << std::endl;
        std::cout << "OBSTACLE" << std::endl;
        std::cout << "PATH_START" << std::endl;
        
        // Loop through and print the waypoints in a machine-readable format.
        for (auto const& state : path.getStates()) {
            const Eigen::Map<Eigen::VectorXd>& x = *state->as<ob::ConstrainedStateSpace::StateType>();
            std::cout << x[0] << " " << x[1] << " " << x[2] << std::endl;
        }

        std::cout << "PATH_END" << std::endl;
    }
    else
    {
        OMPL_WARN("No solution found!");
    }
}

int main(int argc, char **argv)
{
    std::cout << "Starting OMPL Constrained Planning Example..." << std::endl;
    plan();
    return 0;
}
