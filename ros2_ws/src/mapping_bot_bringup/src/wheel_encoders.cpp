#include <charconv>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "gz_ros2_control/gz_system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"

namespace mapping_bot_bringup
{
using gz_ros2_control::GazeboSimSystemInterface;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class WheelEncoders final : public GazeboSimSystemInterface
{
public:
  bool initSim(
    rclcpp::Node::SharedPtr & node, std::map<std::string, sim::Entity> & joints,
    const hardware_interface::HardwareInfo & info, sim::EntityComponentManager & ecm,
    unsigned int update_rate) override
  {
    for (const auto & joint : info.joints) {
      const auto parameter = joint.parameters.find("encoder_counts_per_rev");
      if (parameter == joint.parameters.end()) {
        continue;
      }
      const auto & value = parameter->second;
      unsigned int counts = 0;
      const auto end = value.data() + value.size();
      const auto parsed = std::from_chars(value.data(), end, counts);
      if (parsed.ec != std::errc{} || parsed.ptr != end) {
        RCLCPP_ERROR(node->get_logger(), "%s requires a nonnegative integer for encoder_counts_per_rev",
          joint.name.c_str());
        return false;
      }
      if (counts > 0) {
        encoders_[joint.name].radians_per_count = 2.0 * std::acos(-1.0) / counts;
      }
    }

    try {
      gazebo_system_ = loader_.createUniqueInstance(gazebo_plugin_);
    } catch (const pluginlib::PluginlibException & error) {
      RCLCPP_ERROR(node->get_logger(), "Could not load GazeboSimSystem: %s", error.what());
      return false;
    }
    return gazebo_system_->initSim(node, joints, info, ecm, update_rate);
  }

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    const auto result = GazeboSimSystemInterface::on_init(params);
    if (result != CallbackReturn::SUCCESS) {
      return result;
    }
    auto gazebo_params = params;
    gazebo_params.hardware_info.hardware_plugin_name = gazebo_plugin_;
    return gazebo_system_->on_init(gazebo_params);
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override
  {
    return gazebo_system_->on_configure(state);
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    for (auto & [name, encoder] : encoders_) {
      encoder.has_sample = false;
    }
    return gazebo_system_->on_activate(state);
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    return gazebo_system_->on_deactivate(state);
  }

  // Override the state interface export to replace the position interface with our own encoder-based interface.
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    auto gazebo_states = gazebo_system_->export_state_interfaces();
    std::vector<hardware_interface::StateInterface> states;
    states.reserve(gazebo_states.size());
    for (auto & state : gazebo_states) {
      const auto wheel = encoders_.find(state.get_prefix_name());
      if (wheel != encoders_.end() && state.get_interface_name() == hardware_interface::HW_IF_POSITION) {
        states.emplace_back(wheel->first, hardware_interface::HW_IF_POSITION, &wheel->second.position);
        wheel->second.raw_position.emplace(std::move(state));
      } else if (
        wheel != encoders_.end() && state.get_interface_name() == hardware_interface::HW_IF_VELOCITY)
      {
        states.emplace_back(wheel->first, hardware_interface::HW_IF_VELOCITY, &wheel->second.velocity);
      } else {
        states.emplace_back(std::move(state));
      }
    }
    return states;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    return gazebo_system_->export_command_interfaces();
  }

  return_type perform_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override
  {
    return gazebo_system_->perform_command_mode_switch(start, stop);
  }

  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    const auto result = gazebo_system_->read(time, period);
    if (result != return_type::OK) {
      return result;
    }

    const double elapsed = period.seconds();
    for (auto & [name, encoder] : encoders_) {
      if (!encoder.raw_position) {
        return return_type::ERROR;
      }
      const auto angle = encoder.raw_position->get_optional();
      if (!angle || !std::isfinite(*angle)) {
        encoder.has_sample = false;
        encoder.velocity = 0.0;
        continue;
      }
      // Quantize the accumulated angle so fractional motion carries over between reads.
      const double count = std::round(*angle / encoder.radians_per_count);
      const double position = count * encoder.radians_per_count;
      encoder.velocity = encoder.has_sample && elapsed > 0.0
        ? (position - encoder.position) / elapsed : 0.0;
      encoder.position = position;
      encoder.has_sample = true;
    }
    return result;
  }

  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    return gazebo_system_->write(time, period);
  }

private:
  struct Encoder
  {
    std::optional<hardware_interface::StateInterface> raw_position;
    double radians_per_count = 0.0;
    double position = 0.0;
    double velocity = 0.0;
    bool has_sample = false;
  };

  static constexpr char gazebo_plugin_[] = "gz_ros2_control/GazeboSimSystem";
  pluginlib::ClassLoader<GazeboSimSystemInterface> loader_{
    "gz_ros2_control", "gz_ros2_control::GazeboSimSystemInterface"};
  pluginlib::UniquePtr<GazeboSimSystemInterface> gazebo_system_;
  std::map<std::string, Encoder> encoders_;
};
}  // namespace mapping_bot_bringup

PLUGINLIB_EXPORT_CLASS(mapping_bot_bringup::WheelEncoders, gz_ros2_control::GazeboSimSystemInterface)
