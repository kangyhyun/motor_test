cmake_minimum_required(VERSION 3.10)
project(motor_test)

add_definitions(-Wall -Werror)

find_package(catkin REQUIRED COMPONENTS
        roscpp
        controller_interface
        hardware_interface
        control_toolbox
        geometry_msgs
        sensor_msgs
        std_msgs
        pluginlib
        effort_controllers
        dynamic_reconfigure
)

generate_dynamic_reconfigure_options(
        cfg/SingleMotor.cfg
)
catkin_package(
        CATKIN_DEPENDS
        roscpp
        controller_interface
        hardware_interface
        control_toolbox
        geometry_msgs
        sensor_msgs
        std_msgs
        dynamic_reconfigure
)
include_directories(
        include
        ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME} SHARED
        src/single_motor_controller.cpp
)

target_link_libraries(${PROJECT_NAME}
        ${catkin_LIBRARIES}
)

add_dependencies(${PROJECT_NAME}
        ${${PROJECT_NAME}_EXPORTED_TARGETS}
        ${catkin_EXPORTED_TARGETS}
)