#include "onrobot_driver/rg_hardware_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cmath>
#include <limits>
#include <algorithm>

namespace rg_hardware_interface
{

    RGHardwareInterface::RGHardwareInterface()
        : finger_width_state_(0.0),
          finger_width_command_(0.0),
          last_sent_command_(std::numeric_limits<double>::quiet_NaN())
    {
    }

    RGHardwareInterface::~RGHardwareInterface()
    {
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_init(const hardware_interface::HardwareInfo &info)
    {
        // Retrieve the gripper type from the hardware parameters.
        if (info.hardware_parameters.find("onrobot_type") != info.hardware_parameters.end())
        {
            onrobot_type_ = info.hardware_parameters.at("onrobot_type");
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing onrobot_type parameter");
            return hardware_interface::CallbackReturn::ERROR;
        }
        // Check for valid gripper type.
        if (onrobot_type_ != "rg2" && onrobot_type_ != "rg6")
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Invalid onrobot_type: %s", onrobot_type_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        // Retrieve the connection type from the hardware parameters.
        if (info.hardware_parameters.find("connection_type") != info.hardware_parameters.end())
        {
            connection_type_ = info.hardware_parameters.at("connection_type");
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing connection_type parameter");
            return hardware_interface::CallbackReturn::ERROR;
        }
        // Check for TCP connection parameters.
        if (connection_type_ == "tcp")
        {
            if (info.hardware_parameters.find("ip_address") != info.hardware_parameters.end() &&
                info.hardware_parameters.find("port") != info.hardware_parameters.end())
            {
                ip_address_ = info.hardware_parameters.at("ip_address");
                port_ = std::stoi(info.hardware_parameters.at("port"));
            }
            else
            {
                RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing ip_address or port for TCP connection");
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        // Check for Serial connection parameters.
        else if (connection_type_ == "serial")
        {
            if (info.hardware_parameters.find("device") != info.hardware_parameters.end())
            {
                device_ = info.hardware_parameters.at("device");
            }
            else
            {
                RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing device parameter for Serial connection");
                return hardware_interface::CallbackReturn::ERROR;
            }
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Unsupported connection_type: %s", connection_type_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        // Retrieve the prefix from the hardware parameters.
        if (info.hardware_parameters.find("prefix") != info.hardware_parameters.end())
        {
            prefix_ = info.hardware_parameters.at("prefix");
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Missing prefix parameter");
            return hardware_interface::CallbackReturn::ERROR;
        }

        // Initialise joint variables
        finger_width_state_ = 0.0;
        finger_width_command_ = 0.0;
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
    {
        // Create the RG instance.
        try
        {
            if (connection_type_ == "tcp")
            {
                gripper_ = std::make_unique<RG>(onrobot_type_, ip_address_, port_);
            }
            else if (connection_type_ == "serial")
            {
                gripper_ = std::make_unique<RG>(onrobot_type_, device_);
            }

            // Get the starting width of the gripper.
            finger_width_state_ = gripper_->getWidthWithOffset();
            // Set the command to the current state to avoid moving to 0.0 at start.
            // finger_width_command_ = finger_width_state_;
            finger_width_command_ = std::clamp(finger_width_state_, 0.0, 0.099);
            last_sent_command_ = finger_width_command_;
            RCLCPP_INFO(
                rclcpp::get_logger("RGHardwareInterface"),
                "Width: %.6f m, Width with offset: %.6f m, Offset: %.6f m",
                gripper_->getWidth(),
                finger_width_state_,
                gripper_->getFingertipOffset()
            );

            gripper_->getStatusAndPrint();
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Failed to create RG instance: %s", e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_cleanup(const rclcpp_lifecycle::State &)
    {
        if (gripper_)
        {
            gripper_.reset();
            gripper_.release();
        }
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
    {
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
    {
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_shutdown(const rclcpp_lifecycle::State &)
    {
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RGHardwareInterface::on_error(const rclcpp_lifecycle::State &)
    {
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> RGHardwareInterface::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;
        state_interfaces.emplace_back(hardware_interface::StateInterface(prefix_ + "finger_width", "position", &finger_width_state_));
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> RGHardwareInterface::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;
        command_interfaces.emplace_back(hardware_interface::CommandInterface(prefix_ + "finger_width", "position", &finger_width_command_));
        return command_interfaces;
    }

    hardware_interface::return_type RGHardwareInterface::read(const rclcpp::Time &,
                                                              const rclcpp::Duration &period)
    {
        std::lock_guard<std::mutex> lock(hw_interface_mutex_);
        if (!gripper_)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Gripper not initialised");
            return hardware_interface::return_type::ERROR;
        }
        try
        {
            finger_width_state_ = gripper_->getWidthWithOffset();
            // Read gripper status at approximately 10 Hz.
            status_elapsed_s_ += period.seconds();

            if (status_elapsed_s_ >= 0.1)
            {
                status_elapsed_s_ = 0.0;

                auto status = gripper_->getStatus();

                // Log only when the status changes.
                if (status != last_gripper_status_)
                {
                    if (status.size() >= 7 && status[0] != -1)
                    {
                        RCLCPP_INFO(
                            rclcpp::get_logger("RGHardwareInterface"),
                            "RG status: busy=%d, grip_detected=%d, "
                            "switch_1=%d, circuit_1=%d, "
                            "switch_2=%d, circuit_2=%d, "
                            "any_switch=%d",
                            status[0], status[1], status[2],
                            status[3], status[4], status[5],
                            status[6]
                        );
                    }
                    else
                    {
                        RCLCPP_WARN(
                            rclcpp::get_logger("RGHardwareInterface"),
                            "Failed to read gripper status"
                        );
                    }

                    last_gripper_status_ = status;
                }
        }
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Failed to read gripper state: %s", e.what());
            return hardware_interface::return_type::ERROR;
        }
        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type RGHardwareInterface::write(const rclcpp::Time &,
                                                               const rclcpp::Duration &)
    {
        std::lock_guard<std::mutex> lock(hw_interface_mutex_);
        if (!gripper_)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Gripper not initialised");
            return hardware_interface::return_type::ERROR;
        }

        // Reject invalid commands.
        if (!std::isfinite(finger_width_command_) ||
            finger_width_command_ < 0.0 ||
            finger_width_command_ > 0.1)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"),
                        "Invalid gripper command: %f", finger_width_command_);
            return hardware_interface::return_type::ERROR;
        }

        // Skip unchanged commands (resolution: 0.1 mm).
        if (!std::isnan(last_sent_command_) &&
            std::fabs(finger_width_command_ - last_sent_command_) < 1e-4)
        {
            return hardware_interface::return_type::OK;
        }

        try
        {
            gripper_->moveGripper(finger_width_command_);
            last_sent_command_ = finger_width_command_;
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("RGHardwareInterface"), "Failed to write command to gripper: %s", e.what());
            return hardware_interface::return_type::ERROR;
        }
        return hardware_interface::return_type::OK;
    }

} // namespace rg_hardware_interface

// Export the hardware interface as a plugin for ros2_control.
PLUGINLIB_EXPORT_CLASS(rg_hardware_interface::RGHardwareInterface, hardware_interface::ActuatorInterface)
