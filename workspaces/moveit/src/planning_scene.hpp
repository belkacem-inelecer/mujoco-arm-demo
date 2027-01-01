#pragma once

#include <moveit/planning_scene/planning_scene.hpp>
#include <string>

namespace mrp {
/** Append the static boxes and cylinders from a JSON snapshot to the collision world.
 * Positions and full dimensions are metres in the scene frame. Rotations use xyzw.
 * Throws on missing geometry, a frame mismatch or invalid poses and dimensions.
 * Discard the scene on failure because earlier shapes may already have been added.
 */
void load_cell(planning_scene::PlanningScene& scene, const std::string& file);
}  // namespace mrp
