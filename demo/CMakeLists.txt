cmake_minimum_required(VERSION 3.5)
project(MyOMPLProject CXX)

#Explicitly set the C++ standard to C++14.
#This ensures compatibility with the pre-compiled OMPL library from Homebrew.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

#Find the OMPL library that you installed with Homebrew.
find_package(ompl REQUIRED)
find_package(Boost 1.70 REQUIRED COMPONENTS program_options)

link_directories(/opt/homebrew/lib) 


#Add your executable.
#add_executable(ltlwithtriangulation ltlwithtriangulation.cpp)
add_executable(rigidbodyplanning rigidbodyplanning.cpp)
add_executable(statesampling statesampling.cpp)
add_executable(rigidbodyplanningwithcontrols rigidbodyplanningwithcontrols.cpp)
add_executable(rigidbodyplanningwithintegrationandcontrols rigidbodyplanningwithintegrationandcontrols.cpp)
add_executable(rigidbodyplanningwithodesolverandcontrols rigidbodyplanningwithodesolverandcontrols)
add_executable(hybridsystemplanning hybridsystemplanning.cpp)
add_executable(rigidbodyplanningwithIK rigidbodyplanningwithIK.cpp)
add_executable(geometriccarplanning geometriccarplanning.cpp)
add_executable(dubinsairplane dubinsairplane.cpp)
add_executable(optimalplanning optimalplanning.cpp)
add_executable(hypercubebenchmark hypercubebenchmark.cpp)
add_executable(cforestcirclegridbenchmark cforestcirclegridbenchmark.cpp)


#Link the executable to the OMPL library.
#target_link_libraries(ltlwithtriangulation ${OMPL_LIBRARIES} ompl_control ${Boost_PROGRAM_OPTIONS_LIBRARY})
target_link_libraries(rigidbodyplanning ${OMPL_LIBRARIES})
target_link_libraries(statesampling ${OMPL_LIBRARIES})
target_link_libraries(rigidbodyplanningwithcontrols ${OMPL_LIBRARIES})
target_link_libraries(rigidbodyplanningwithintegrationandcontrols ${OMPL_LIBRARIES})
target_link_libraries(rigidbodyplanningwithodesolverandcontrols ${OMPL_LIBRARIES})
target_link_libraries(hybridsystemplanning ${OMPL_LIBRARIES})
target_link_libraries(rigidbodyplanningwithIK ${OMPL_LIBRARIES})
target_link_libraries(geometriccarplanning ${OMPL_LIBRARIES} ${Boost_PROGRAM_OPTIONS_LIBRARY})
#target_link_libraries(dubinsairplane PUBLIC ${OMPL_LIBRARIES} /opt/homebrew/lib/libompl_tools.dylib Boost::program_options)
target_link_libraries(dubinsairplane PUBLIC ${OMPL_LIBRARIES} Boost::program_options)
target_link_libraries(optimalplanning ${OMPL_LIBRARIES} ${Boost_PROGRAM_OPTIONS_LIBRARY})
target_link_libraries(hypercubebenchmark ${OMPL_LIBRARIES} ${Boost_PROGRAM_OPTIONS_LIBRARY})
target_link_libraries(cforestcirclegridbenchmark ${OMPL_LIBRARIES} ${Boost_PROGRAM_OPTIONS_LIBRARY})
