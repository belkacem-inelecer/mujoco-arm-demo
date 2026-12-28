#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>
#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace mrp_control {
using Sample = sensor_msgs::msg::JointState;
using Targets = std_msgs::msg::Float64MultiArray;
using Result = hardware_interface::return_type;

class Simulation final : public hardware_interface::SystemInterface {
  std::mutex mutex_;
  Sample::ConstSharedPtr latest_;
  rclcpp::Subscription<Sample>::SharedPtr feedback_;
  rclcpp::Publisher<Targets>::SharedPtr targets_;
  std::vector<std::string> names_;
  std::vector<double> last_;

 public:
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    names_.clear();
    for (const auto &joint : get_hardware_info().joints) names_.push_back(joint.name);
    targets_ = get_node()->create_publisher<Targets>("/mrp/position_targets", 1);
    feedback_ = get_node()->create_subscription<Sample>("/joint_states", 1,
      [this](Sample::ConstSharedPtr sample) {
        if (sample->name.size() < names_.size() ||
            !std::equal(names_.begin(), names_.end(), sample->name.begin()) ||
            sample->position.size() < names_.size() ||
            sample->velocity.size() < names_.size() ||
            sample->effort.size() < names_.size()) return;
        std::lock_guard<std::mutex> guard(mutex_);
        latest_ = sample;
      });
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  Result read(const rclcpp::Time &, const rclcpp::Duration &) override {
    Sample::ConstSharedPtr sample;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      sample = latest_;
    }
    if (!sample) return Result::OK;
    for (size_t i = 0; i < names_.size(); ++i) {
      set_state(names_[i] + "/position", sample->position[i]);
      set_state(names_[i] + "/velocity", sample->velocity[i]);
      set_state(names_[i] + "/effort", sample->effort[i]);
    }
    return Result::OK;
  }

  Result write(const rclcpp::Time &, const rclcpp::Duration &) override {
    Targets targets;
    for (const auto &name : names_) {
      const double q = get_command(name + "/position");
      if (!std::isfinite(q)) return Result::OK;
      targets.data.push_back(q);
    }
    if (targets.data != last_ && targets_->get_subscription_count()) {
      targets_->publish(targets);
      last_ = targets.data;
    }
    return Result::OK;
  }
};
}
PLUGINLIB_EXPORT_CLASS(mrp_control::Simulation, hardware_interface::SystemInterface)
