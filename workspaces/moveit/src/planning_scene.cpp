#include "planning_scene.hpp"

#include <geometric_shapes/shapes.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <stdexcept>

namespace mrp {
void load_cell(planning_scene::PlanningScene& scene, const std::string& file) {
  const auto cell = YAML::LoadFile(file);
  const auto shapes_in_cell = cell["shapes"];
  if (cell["frame"].as<std::string>() != scene.getPlanningFrame() || !shapes_in_cell.IsSequence() ||
      !shapes_in_cell.size())
    throw std::runtime_error("Expected static geometry in the planning frame");

  for (const auto& item : shapes_in_cell) {
    const auto kind = item["kind"].as<std::string>();
    const auto scale = item["scale"].as<std::array<double, 3>>();
    const auto p = item["position"].as<std::array<double, 3>>();
    const auto q = item["xyzw"].as<std::array<double, 4>>();
    const Eigen::Quaterniond rotation(q[3], q[0], q[1], q[2]);
    const Eigen::Vector3d position(p[0], p[1], p[2]);
    if (!position.allFinite() || !(std::abs(rotation.norm() - 1.0) < 1e-6))
      throw std::runtime_error("Invalid workcell pose");
    for (double length : scale)
      if (!std::isfinite(length) || length <= 0)
        throw std::runtime_error("Invalid workcell dimension");

    shapes::ShapeConstPtr shape;
    if (kind == "box")
      shape = std::make_shared<shapes::Box>(scale[0], scale[1], scale[2]);
    else if (kind == "cylinder" && scale[0] == scale[1])
      shape = std::make_shared<shapes::Cylinder>(scale[0] / 2, scale[2]);
    else
      throw std::runtime_error("Invalid workcell primitive " + kind);

    scene.getWorldNonConst()->addToObject("workcell", shape,
                                          Eigen::Translation3d(position) * rotation.normalized());
  }
}
}  // namespace mrp
