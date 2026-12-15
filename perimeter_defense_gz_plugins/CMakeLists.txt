cmake_minimum_required(VERSION 3.16)
project(perimeter_defense_gz_plugins)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

# Gazebo is needed only for the two plugins below, not for the nodes. On a machine
# without it (a plain ROS container, a review that only reads the code and runs the
# unit tests) the whole workspace used to stop building here, so say what is missing
# and let everything else build.
find_package(gz_sim_vendor QUIET)
if(NOT gz_sim_vendor_FOUND)
  message(WARNING
    "Gazebo (gz_sim_vendor) not found: ActorDriver and ClockThrottle are not built, "
    "so the walking actors and the clock throttle are unavailable. The ROS nodes, the "
    "launch files and the tests of the other packages are not affected. Install Gazebo "
    "Harmonic (ros-jazzy-ros-gz) and build again to get them.")
  ament_package()
  return()
endif()
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_math_vendor REQUIRED)
find_package(gz-math REQUIRED)

add_library(ActorDriver SHARED src/ActorDriver.cc)
target_link_libraries(ActorDriver
  gz-sim::core
  gz-plugin::register
  gz-transport::core
  gz-msgs::core
  gz-math::core
)
install(TARGETS ActorDriver LIBRARY DESTINATION lib)

add_library(ClockThrottle SHARED src/ClockThrottle.cc)
target_link_libraries(ClockThrottle
  gz-sim::core
  gz-plugin::register
  gz-transport::core
  gz-msgs::core
)
install(TARGETS ClockThrottle LIBRARY DESTINATION lib)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_package()
