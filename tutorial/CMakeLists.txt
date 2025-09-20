cmake_minimum_required(VERSION 3.5)
project(MyOMPLProject CXX)

#Explicitly set the C++ standard to C++14.
#This ensures compatibility with the pre-compiled OMPL library from Homebrew.
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

#Find the OMPL library that you installed with Homebrew.
find_package(ompl REQUIRED)

#Add your executable.
add_executable(ompl_test main.cpp)
add_executable(main2 main2.cpp)
add_executable(main3 main3.cpp)
add_executable(se3 se3.cpp)
add_executable(se3prm se3prm.cpp)
add_executable(main_optimal main_optimal.cpp)
add_executable(main_constrained main_constrained.cpp)
add_executable(main_multilevel main_multilevel.cpp)
add_executable(odesolver odesolver.cpp)
add_executable(main_optimalobjectives main_optimalobjectives.cpp)

#Link the executable to the OMPL library.
target_link_libraries(ompl_test ${OMPL_LIBRARIES})
target_link_libraries(main2 ${OMPL_LIBRARIES})
target_link_libraries(main3 ${OMPL_LIBRARIES})
target_link_libraries(se3 ${OMPL_LIBRARIES})
target_link_libraries(se3prm ${OMPL_LIBRARIES})
target_link_libraries(main_optimal ${OMPL_LIBRARIES})
target_link_libraries(main_constrained ${OMPL_LIBRARIES})
target_link_libraries(main_multilevel ${OMPL_LIBRARIES})
target_link_libraries(odesolver ${OMPL_LIBRARIES})
target_link_libraries(main_optimalobjectives ${OMPL_LIBRARIES})