 #include <ompl/base/SpaceInformation.h>
 #include <ompl/base/spaces/SE3StateSpace.h>
 #include <ompl/geometric/planners/rrt/RRTConnect.h>
 #include <ompl/geometric/SimpleSetup.h>
  
 #include <ompl/config.h>
 #include <iostream>
  
 namespace ob = ompl::base;
 namespace og = ompl::geometric;
  
 bool isStateValid(const ob::State *state) //*state is a pointer of type ompl::base::State, ACTUALLY REFERENCE is better ob::State& state
 {
     // cast the abstract state type to a specific types https://ompl.kavrakilab.org/classompl_1_1base_1_1State.html
     // template function as() https://ompl.kavrakilab.org/classompl_1_1base_1_1State.html#a6178474307b3f364184db9999a639af1
     // traditional C++ cast: dynamic_cast (runtime), static_cast (compile time), (type)variable (C-style)
     const auto *se3state = state->as<ob::SE3StateSpace::StateType>();
  
     // take a specific component, CompoundState https://ompl.kavrakilab.org/classompl_1_1base_1_1CompoundState.html#ab5bd560f3017629a2fc4fce7c52dfbeb
     const auto *pos = se3state->as<ob::RealVectorStateSpace::StateType>(0);
  
     // extract the second component of the state and cast it to what we expect
     const auto *rot = se3state->as<ob::SO3StateSpace::StateType>(1);
  
     // check validity of state defined by pos & rot
  
  
     // return a value that is always true but uses the two variables we define, so we avoid compiler warnings
     //void is untyped pointer, only want to compare if pointers are different, which is yes, bypass compiler warning "unused variable pos and rot"
     return (const void*)rot != (const void*)pos;
 }
  
 void plan()
 {
     // construct the state space we are planning in
     //auto is auto type deduction (basically now it is std::make_shared<ob::SE3StateSpace>)
     //std::make_shared dynamically allocate memory  (heap), comparable with classic "new" => lifetime beyond the scope + at runtime
     //or we can stack allocate ob::SE3StateSpace my_space;   not a pointer, used when the lifetime is gone when out of scope
     //or we can static allocate (global lifetime), not like the other one we define
     //or const int x = 5; is without allocation, simply replace x with 5
     //Normal pointer: *
        // just a variable holding a memory in either stack, heap or static/global data segment
        //pointer to a heap addr int* heap_ptr = new int; ========> needs to delete later
        //pointer to a stack addr int stack_var = 10; int* stack_ptr = &stack_var;
        //pointer to a global addr int stack_var = 10; int* stack_ptr = &stack_var;
    //smart pointer: lonly for heap allocation, because it deletes automatically (unique, shared, weak)
    
     auto space(std::make_shared<ob::SE3StateSpace>());
     // copy initialization T object = value; can involve an implicit conversion
     // direct initialization: more explicit about the type (no type conversion) and can be more efficient because it avoids the creation of temporary objects.
        // parenthesis initialization T object(value);
        // brace initialization T object{value};
        // default initialization T object; (no value yet)

    //in the end, what happened:
        // 1) construct an object of ob::SE3StateSpace() class
        // 2) allocate memory and return a std::make_shared pointer of that on the heap
        // 3) direct parenthesis initialization of this pointer (space is a pointer of type std::shared_ptr<ompl::base::SE3StateSpace>)
  
     // set the bounds for the R^3 part of SE(3) (only the translational part)
     //3 means 3 dimensional (-1, -1, -1) to (1, 1, 1)
     // ob::SE3StateSpace setBounds() always take input of type ob::RealVectorBounds https://ompl.kavrakilab.org/classompl_1_1base_1_1SE3StateSpace.html
     ob::RealVectorBounds bounds(3);
     bounds.setLow(-1);
     bounds.setHigh(1);
  
     space->setBounds(bounds);
    // INITIALIZATION = CONSTRUCTION (except for non-class simple built-in type)
     // construct an instance of  space information from this state space
     // 1) The SpaceInformation object is constructed on the heap.
     // 2) The std::shared_ptr object named si is constructed on the stack and is initialized to manage the SpaceInformation object on the heap.
     auto si(std::make_shared<ob::SpaceInformation>(space));
  
     // set state validity checking for this space
     // central class https://ompl.kavrakilab.org/classompl_1_1base_1_1SpaceInformation.html
     si->setStateValidityChecker(isStateValid);
  
     // create a random start state
     //initialization = construction, passing space in to construct
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1ScopedState.html
     ob::ScopedState<> start(space);
     start.random();
  
     // create a random goal state
     ob::ScopedState<> goal(space);
     goal.random();
  
     // create a problem instance
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1ProblemDefinition.html
     auto pdef(std::make_shared<ob::ProblemDefinition>(si));
  
     // set the start and goal states
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1ProblemDefinition.html
     pdef->setStartAndGoalStates(start, goal);
  
     // create a planner for the defined space
     //https://ompl.kavrakilab.org/classompl_1_1base_1_1Planner.html
     auto planner(std::make_shared<og::RRTConnect>(si));
  
     // set the problem we are trying to solve for the planner
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1Planner.html
     planner->setProblemDefinition(pdef);
  
     // perform setup steps for the planner
     // https://ompl.kavrakilab.org/classompl_1_1geometric_1_1RRTConnect.html
     planner->setup();
  
  
     // print the settings for this space
     //https://ompl.kavrakilab.org/classompl_1_1base_1_1SpaceInformation.html
     si->printSettings(std::cout);
  
     // print the problem settings
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1ProblemDefinition.html
     pdef->print(std::cout);
  
     // attempt to solve the problem within one second of planning time
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1Planner.html
     ob::PlannerStatus solved = planner->ob::Planner::solve(1.0);
  
     if (solved)
     {
         // get the goal representation from the problem definition (not the same as the goal state)
         // and inquire about the found path
         // https://ompl.kavrakilab.org/classompl_1_1base_1_1ProblemDefinition.html
         ob::PathPtr path = pdef->getSolutionPath();
         std::cout << "Found solution:" << std::endl;
  
         // print the path to screen
         path->print(std::cout);
     }
     else
         std::cout << "No solution found" << std::endl;
 }
  
 void planWithSimpleSetup()
 {
     // construct the state space we are planning in
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1SE3StateSpace.html
     auto space(std::make_shared<ob::SE3StateSpace>());
  
     // set the bounds for the R^3 part of SE(3)
     ob::RealVectorBounds bounds(3);
     bounds.setLow(-1);
     bounds.setHigh(1);
  
     space->setBounds(bounds);
  
     // define a simple setup class
     // https://ompl.kavrakilab.org/classompl_1_1control_1_1SimpleSetup.html
     og::SimpleSetup ss(space);
  
     // set state validity checking for this space
     // https://ompl.kavrakilab.org/classompl_1_1control_1_1SimpleSetup.html
     ss.setStateValidityChecker([](const ob::State *state) { return isStateValid(state); });
  
     // create a random start state
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1ScopedState.html
     ob::ScopedState<> start(space);
     start.random();
  
     // create a random goal state
     // https://ompl.kavrakilab.org/classompl_1_1base_1_1ScopedState.html
     ob::ScopedState<> goal(space);
     goal.random();
  
     // set the start and goal states
     // https://ompl.kavrakilab.org/classompl_1_1control_1_1SimpleSetup.html
     ss.setStartAndGoalStates(start, goal);
  
     // this call is optional, but we put it in to get more output information
     // https://ompl.kavrakilab.org/classompl_1_1control_1_1SimpleSetup.html
     ss.setup();
     ss.print();
  
     // attempt to solve the problem within one second of planning time
     // https://ompl.kavrakilab.org/classompl_1_1control_1_1SimpleSetup.html
     ob::PlannerStatus solved = ss.solve(1.0);
  
     if (solved)
     {
         std::cout << "Found solution:" << std::endl;
         // print the path to screen
         // https://ompl.kavrakilab.org/classompl_1_1geometric_1_1SimpleSetup.html
         ss.simplifySolution();
         ss.getSolutionPath().print(std::cout);
     }
     else
         std::cout << "No solution found" << std::endl;
 }
  
 int main(int /*argc*/, char ** /*argv*/)
 {
     std::cout << "OMPL version: " << OMPL_VERSION << std::endl;
  
     plan();
  
     std::cout << std::endl << std::endl;
  
     planWithSimpleSetup();
  
     return 0;
 }