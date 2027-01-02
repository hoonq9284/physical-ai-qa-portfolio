cmake_minimum_required(VERSION 3.16)
project(planning_context LANGUAGES CXX)
find_package(Python COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_planners_ompl REQUIRED)
# Jazzy 패키지는 내보낸 경로와 실제 헤더 설치 폴더가 다를 수 있다.
find_path(PLANNER_HEADERS moveit/ompl_interface/ompl_interface.hpp
          HINTS "${moveit_planners_ompl_DIR}/../../../include"
          PATH_SUFFIXES moveit_planners_ompl moveit_planners REQUIRED)
find_package(ompl REQUIRED)
set_property(TARGET moveit_planners_ompl::moveit_ompl_interface PROPERTY
             INTERFACE_INCLUDE_DIRECTORIES "${PLANNER_HEADERS};${OMPL_INCLUDE_DIRS}")

pybind11_add_module(planning_context context.cpp)
target_link_libraries(planning_context PRIVATE rclcpp::rclcpp moveit_planners_ompl::moveit_ompl_interface)
install(TARGETS planning_context LIBRARY DESTINATION lib/python${Python_VERSION_MAJOR}.${Python_VERSION_MINOR}/dist-packages)
