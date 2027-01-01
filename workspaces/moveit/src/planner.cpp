// Plan in process. No controller or execution interface is created.
#include <fstream>
#include <iomanip>
#include <iostream>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

#include "planning_scene.hpp"

/** Read one required robot-description file or raise with its path. */
std::string read_file(const std::string& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("Cannot read " + path);
  return {std::istreambuf_iterator<char>(input), {}};
}

/** Plan and collision-check a bounded Panda path, then export sampled joint states. */
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): Matches the planner CLI arguments.
void plan(const std::string& dir, const std::string& start, const std::string& goal) {
  auto node = std::make_shared<rclcpp::Node>(
      "mrp_planner", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  robot_model_loader::RobotModelLoader::Options options(read_file(dir + "/panda.urdf"),
                                                        read_file(dir + "/panda.srdf"));
  options.load_kinematics_solvers = false;
  robot_model_loader::RobotModelLoader loader(node, options);
  auto model = loader.getModel();
  if (!model || model->getModelFrame() != "link0")
    throw std::runtime_error("Expected Panda model rooted at link0");
  const auto* arm = model->getJointModelGroup("panda_arm");
  if (!arm || !arm->isChain() || arm->getVariableCount() != 7 || !arm->hasLinkModel("hand"))
    throw std::runtime_error("Expected seven-axis panda_arm ending at hand");
  for (const auto& name : arm->getVariableNames()) {
    const auto& bounds = model->getVariableBounds(name);
    if (!bounds.position_bounded_ || !bounds.velocity_bounded_ || bounds.max_velocity_ <= 0)
      throw std::runtime_error("Missing limits for " + name);
  }
  auto scene = std::make_shared<planning_scene::PlanningScene>(model);
  mrp::load_cell(*scene, dir + "/cell.json");
  auto& initial = scene->getCurrentStateNonConst();
  initial.setVariablePosition("finger_joint1", 0.04);
  initial.setVariablePosition("finger_joint2", 0.04);
  auto set_pose = [&](moveit::core::RobotState& state, const std::string& pose) {
    if (!state.setToDefaultValues(arm, pose) || !state.satisfiesBounds(arm))
      throw std::runtime_error("Invalid Panda pose " + pose);
    state.update();
    if (scene->isStateColliding(state, arm->getName()))
      throw std::runtime_error("Collision at " + pose);
  };
  set_pose(initial, start);
  auto target = initial;
  set_pose(target, goal);

  pluginlib::ClassLoader<planning_interface::PlannerManager> plugins(
      "moveit_core", "planning_interface::PlannerManager");
  auto manager = plugins.createSharedInstance("ompl_interface/OMPLPlanner");
  if (!manager->initialize(model, node, "ompl"))
    throw std::runtime_error("OMPL initialization failed");
  planning_interface::MotionPlanRequest request;
  moveit::core::robotStateToRobotStateMsg(initial, request.start_state);
  request.workspace_parameters.header.frame_id = model->getModelFrame();
  auto& low = request.workspace_parameters.min_corner;
  auto& high = request.workspace_parameters.max_corner;
  low.x = low.y = low.z = -2.0;
  high.x = high.y = high.z = 2.0;
  request.group_name = arm->getName();
  request.planner_id = "RRTConnect";
  request.allowed_planning_time = 5.0;
  request.num_planning_attempts = 1;
  request.goal_constraints.push_back(
      kinematic_constraints::constructGoalConstraints(target, arm, 1e-5));
  planning_interface::MotionPlanResponse result;
  auto context = manager->getPlanningContext(scene, request, result.error_code);
  if (context) context->solve(result);
  if (!result || !result.trajectory || result.trajectory->empty())
    throw std::runtime_error("OMPL planning failed, code " + std::to_string(result.error_code.val));

  const auto& path = *result.trajectory;
  if (initial.distance(path.getFirstWayPoint(), arm) > .001 ||
      target.distance(path.getLastWayPoint(), arm) > .001)
    throw std::runtime_error("Path endpoints differ from requested states");
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(dir + "/path.txt");
  for (const auto& name : arm->getVariableNames()) out << name << ' ';
  out << '\n' << std::setprecision(17);
  auto write_point = [&](moveit::core::RobotState& state) {
    if (!state.satisfiesBounds(arm)) throw std::runtime_error("Path violates joint limits");
    if (scene->isStateColliding(state, arm->getName()))
      throw std::runtime_error("Collision along planned path");
    for (const auto& name : arm->getVariableNames()) out << state.getVariablePosition(name) << ' ';
    out << '\n';
  };
  // Preserve corners and limit joint group distance between exported samples.
  constexpr double resolution = 0.005;
  // The mutable collision-check overload refreshes transforms after interpolation.
  auto sample = path.getFirstWayPoint();
  write_point(sample);
  for (size_t i = 1; i < path.getWayPointCount(); ++i) {
    const auto& from = path.getWayPoint(i - 1);
    const auto& to = path.getWayPoint(i);
    const size_t steps = 1 + static_cast<size_t>(from.distance(to, arm) / resolution);
    for (size_t step = 1; step <= steps; ++step) {
      from.interpolate(to, static_cast<double>(step) / static_cast<double>(steps), sample, arm);
      write_point(sample);
    }
  }
  out.close();
  std::cout << "PASS panda_arm " << start << " -> " << goal << '\n';
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    if (argc < 4) throw std::runtime_error("Expected directory, start and goal");
    plan(argv[1], argv[2], argv[3]);
  } catch (const std::exception& error) {
    std::cerr << "Planning failed: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
