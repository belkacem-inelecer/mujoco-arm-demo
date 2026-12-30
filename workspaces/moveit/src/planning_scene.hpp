#pragma once

#include <moveit/planning_scene/planning_scene.hpp>
#include <string>

namespace mrp
{
void load_cell(planning_scene::PlanningScene& scene, const std::string& file);
}
