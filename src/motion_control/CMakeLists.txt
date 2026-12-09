cmake_minimum_required(VERSION 3.20)
project(motion_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(BUILD_DEMO "Build motion control demo executables" OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(interfaces REQUIRED)
find_package(kinematics REQUIRED)
find_package(sensor_msgs REQUIRED)

function(panoptes_target_dependencies target)
    if(COMMAND ament_target_dependencies)
        ament_target_dependencies(${target} ${ARGN})
    else()
        foreach(dependency IN LISTS ARGN)
            if(DEFINED ${dependency}_TARGETS AND ${dependency}_TARGETS)
                target_link_libraries(${target} ${${dependency}_TARGETS})
            else()
                target_link_libraries(${target} ${dependency}::${dependency})
            endif()
        endforeach()
    endif()
endfunction()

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

add_executable(motion_control_node 
  src/main.cpp 
  src/motion_control_node.cpp
)
target_include_directories(motion_control_node PRIVATE include)
target_link_libraries(motion_control_node kinematics::kinematics)
panoptes_target_dependencies(motion_control_node rclcpp sensor_msgs interfaces)

install(TARGETS motion_control_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_DEMO)
    add_executable(dummy_operator demo/dummy_operator.cpp)
    panoptes_target_dependencies(dummy_operator rclcpp interfaces)

    add_executable(dummy_actuator demo/dummy_actuator.cpp)
    panoptes_target_dependencies(dummy_actuator rclcpp sensor_msgs interfaces)

    install(TARGETS
        dummy_operator
        dummy_actuator
        DESTINATION lib/${PROJECT_NAME}
    )
endif()

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)

    # get kinematics include directories without linking real implementation
    get_target_property(KINEMATICS_INCLUDE_DIRS kinematics::kinematics
        INTERFACE_INCLUDE_DIRECTORIES)

    # test_trajectory
    ament_add_gtest(test_trajectory
        test/test_trajectory.cpp
    )
    target_include_directories(test_trajectory PRIVATE include)

    # test_motion_control_pubsub
    ament_add_gtest(test_motion_control_pubsub
        test/test_motion_control_pubsub.cpp
        test/stubs/stub_kinematics.cpp
        src/motion_control_node.cpp
    )
    target_include_directories(test_motion_control_pubsub PRIVATE
        include
        ${KINEMATICS_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures
    )
    panoptes_target_dependencies(test_motion_control_pubsub rclcpp sensor_msgs interfaces)

    # test_motion_control_fault
    ament_add_gtest(test_motion_control_fault
        test/test_motion_control_fault.cpp
        test/stubs/stub_kinematics.cpp
        src/motion_control_node.cpp
    )
    target_include_directories(test_motion_control_fault PRIVATE
        include
        ${KINEMATICS_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures
    )
    panoptes_target_dependencies(test_motion_control_fault rclcpp sensor_msgs interfaces)

    # test_motion_control_state
    ament_add_gtest(test_motion_control_state
        test/test_motion_control_state.cpp
        test/stubs/stub_kinematics.cpp
        src/motion_control_node.cpp
    )
    target_include_directories(test_motion_control_state PRIVATE
        include
        ${KINEMATICS_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures
    )
    panoptes_target_dependencies(test_motion_control_state rclcpp sensor_msgs interfaces)
endif()

ament_package()
