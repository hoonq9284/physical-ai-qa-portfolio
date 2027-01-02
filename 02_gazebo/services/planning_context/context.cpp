// 화면의 rclpy 초기화와 별개로 MoveIt Core의 로그 노드는 rclcpp를 사용한다.
// 종료 신호는 기존 화면에서 처리하고 여기에서 초기화한 경우에만 문맥을 정리한다.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <rclcpp/utilities.hpp>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/ompl_interface/ompl_interface.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>

// 화면에서 검사한 것과 같은 형상, 파지한 물체, 펜스를 유지한 채 실제 이송 경로를 구한다.
// 관절 목표는 라디안이다. 손가락 간격은 계획 중 고정하고 여섯 회전 관절만 계획한다.
std::vector<std::vector<double>> plan_transfer(
    const planning_scene::PlanningScene& scene, const std::vector<double>& target) {
  auto group = scene.getRobotModel()->getJointModelGroup("arm");
  if (!group || group->getVariableCount() != target.size()) {
    throw std::invalid_argument("arm joint count mismatch");
  }
  auto goal = scene.getCurrentState();
  goal.setJointGroupPositions(group, target);
  planning_interface::MotionPlanRequest request;
  // 관절값과 그리퍼에 연결한 부품을 함께 보낸다. 작업 영역은 월드 좌표계의 m 단위다.
  moveit::core::robotStateToRobotStateMsg(scene.getCurrentState(), request.start_state, true);
  request.workspace_parameters.header.frame_id = "world";
  auto& lower = request.workspace_parameters.min_corner;
  auto& upper = request.workspace_parameters.max_corner;
  lower.x = lower.y = -1.0;
  lower.z = 0.0;
  upper.x = upper.y = 1.0;
  upper.z = 2.0;
  request.group_name = "arm";
  request.allowed_planning_time = 1.0;
  request.num_planning_attempts = 1;
  request.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(goal, group, 1e-7));

  auto node = rclcpp::Node::make_shared("transfer_planner");
  planning_interface::PlannerConfigurationSettings configuration;
  configuration.name = configuration.group = request.group_name;
  configuration.config["type"] = "geometric::RRTConnect";
  ompl_interface::OMPLInterface planner(scene.getRobotModel(), {{"arm", configuration}}, node, "ompl");
  auto context = planner.getPlanningContext(scene.diff(), request);
  if (!context) {
    throw std::runtime_error("MoveIt planning context unavailable");
  }
  planning_interface::MotionPlanResponse response;
  context->solve(response);
  if (!response || !response.trajectory) {
    throw std::runtime_error("MoveIt transfer planning failed");
  }
  std::vector<std::vector<double>> positions;
  for (size_t index = 0; index < response.trajectory->getWayPointCount(); ++index) {
    std::vector<double> angles;
    response.trajectory->getWayPoint(index).copyJointGroupPositions(group, angles);
    positions.push_back(angles);
  }
  return positions;
}

PYBIND11_MODULE(planning_context, module) {
  module.def("plan_transfer", &plan_transfer);
  module.def("initialize", [] {
    if (rclcpp::ok()) {
      return;
    }
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    auto shutdown = pybind11::cpp_function([] { rclcpp::shutdown(); });
    pybind11::module_::import("atexit").attr("register")(shutdown);
  });
}
