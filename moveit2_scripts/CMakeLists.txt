cmake_minimum_required(VERSION 3.8)
project(moveit2_scripts)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(custom_msgs REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_executable(pick_and_place
    src/pick_and_place.cpp)

add_executable(pick_and_place_real
    src/pick_and_place_real.cpp)

add_executable(pick_and_place_perception
    src/pick_and_place_perception.cpp)

add_executable(pick_and_place_perception_real
    src/pick_and_place_perception_real.cpp)

add_executable(swap_cubes
    src/swap_cubes.cpp)

target_include_directories(swap_cubes
    PUBLIC include)

add_executable(swap_cubes_real
    src/swap_cubes_real.cpp)

target_include_directories(swap_cubes_real
    PUBLIC include)

target_include_directories(pick_and_place
    PUBLIC include)

target_include_directories(pick_and_place_real
    PUBLIC include)

target_include_directories(pick_and_place_perception
    PUBLIC include)

target_include_directories(pick_and_place_perception_real
    PUBLIC include)

ament_target_dependencies(swap_cubes
    ament_cmake
	moveit_msgs
	moveit_core
	moveit_ros_planning_interface
    rclcpp)

ament_target_dependencies(swap_cubes_real
    ament_cmake
	moveit_msgs
	moveit_core
	moveit_ros_planning_interface
    rclcpp)

ament_target_dependencies(pick_and_place
    ament_cmake
	moveit_msgs
	moveit_core
	moveit_ros_planning_interface
    rclcpp)

ament_target_dependencies(pick_and_place_real
    ament_cmake
	moveit_msgs
	moveit_core
	moveit_ros_planning_interface
    rclcpp)

ament_target_dependencies(pick_and_place_perception
    ament_cmake
	moveit_msgs
	moveit_core
	moveit_ros_planning_interface
    rclcpp
	custom_msgs)

ament_target_dependencies(pick_and_place_perception_real
    ament_cmake
	moveit_msgs
	moveit_core
	moveit_ros_planning_interface
    rclcpp
	custom_msgs)

install(TARGETS 
    pick_and_place
	pick_and_place_real
	pick_and_place_perception
	pick_and_place_perception_real
	swap_cubes
	swap_cubes_real
    DESTINATION lib/${PROJECT_NAME}
)

# Install the launch file
install(DIRECTORY 
    launch
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
