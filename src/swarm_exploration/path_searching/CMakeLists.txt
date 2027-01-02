cmake_minimum_required(VERSION 2.8.3)
project(path_searching)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++11")
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")

find_package(Eigen3 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  plan_env
)


catkin_package(
 INCLUDE_DIRS include
 LIBRARIES path_searching
 CATKIN_DEPENDS plan_env
#  DEPENDS system_lib
)

include_directories( 
    SYSTEM 
    include 
    ${catkin_INCLUDE_DIRS}
    ${Eigen3_INCLUDE_DIRS} 
)

add_library( path_searching 
    src/kinodynamic_astar.cpp 
    src/astar2.cpp
    )
target_link_libraries( path_searching
    ${catkin_LIBRARIES} 
    )  

if(CATKIN_ENABLE_TESTING AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_executable(kinodynamic_samples_test test/kinodynamic_samples_test.cpp)
  target_compile_options(kinodynamic_samples_test PRIVATE -fno-access-control)
  target_link_libraries(kinodynamic_samples_test path_searching ${catkin_LIBRARIES})
  add_test(NAME kinodynamic_samples COMMAND kinodynamic_samples_test)
endif()
