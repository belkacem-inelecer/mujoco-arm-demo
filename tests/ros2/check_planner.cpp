#include <exception>
#include <iostream>
#include <string>

#include <moveit/planning_interface/planning_interface.hpp>
#include <pluginlib/class_loader.hpp>

// Exercise dynamic loading without a robot description, ROS graph or display.
int main(int argc, char ** argv)
{
  const std::string plugin = argc > 1 ? argv[1] : "ompl_interface/OMPLPlanner";
  try {
    pluginlib::ClassLoader<planning_interface::PlannerManager> loader(
      "moveit_core", "planning_interface::PlannerManager");
    auto planner = loader.createSharedInstance(plugin);
    if (!planner) {
      std::cerr << "FAIL empty planner instance for " << plugin << '\n';
      return 1;
    }
    std::cout << "PASS loaded " << plugin << '\n';
  } catch (const std::exception & error) {
    std::cerr << "FAIL loading " << plugin << " — " << error.what() << '\n';
    return 1;
  }
}
