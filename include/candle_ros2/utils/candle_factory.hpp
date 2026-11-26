#pragma once
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

/* Utils */
#include "candle_ros2/utils/candle_params.hpp"

/* CANdle-SDK */
#include "candle.hpp"

namespace candle_ros2::detail
{
class HostTimeoutBoundedInterface final : public mab::I_CommunicationInterface
{
  public:
    HostTimeoutBoundedInterface(
        std::unique_ptr<mab::I_CommunicationInterface>&& interface, u32 hostTimeoutMs)
        : m_interface(std::move(interface)), m_hostTimeoutMs(hostTimeoutMs)
    {
    }

    Error_t connect() override
    {
        return m_interface->connect();
    }

    Error_t disconnect() override
    {
        return m_interface->disconnect();
    }

    Error_t transfer(std::vector<u8> data, const u32 timeoutMs) override
    {
        return m_interface->transfer(
            std::move(data), std::min(timeoutMs, m_hostTimeoutMs));
    }

    std::pair<std::vector<u8>, Error_t> transfer(
        std::vector<u8> data,
        const u32       timeoutMs,
        const size_t    expectedReceivedDataSize) override
    {
        return m_interface->transfer(std::move(data),
                                     std::min(timeoutMs, m_hostTimeoutMs),
                                     expectedReceivedDataSize);
    }

  private:
    std::unique_ptr<mab::I_CommunicationInterface> m_interface;
    u32                                            m_hostTimeoutMs;
};
}  // namespace candle_ros2::detail

inline candleParams_S readParams(const rclcpp::Node::SharedPtr& node)
{
    node->declare_parameter<std::string>("data_rate", "1M");
    node->declare_parameter<std::string>("bus", "USB");
    node->declare_parameter<std::string>("usb_serial", "");
    node->declare_parameter<std::string>("default_qos", "Reliable");
    node->declare_parameter<std::string>("joint_name_prefix", "md_");
    node->declare_parameter<double>("gripper_open_position_rad", 0.0);
    node->declare_parameter<double>("gripper_closed_position_rad", 0.75);
    node->declare_parameter<double>("gripper_impedance_kp", 12.5);
    node->declare_parameter<double>("gripper_impedance_kd", 0.05);
    node->declare_parameter<double>("gripper_impedance_ki", 2.0);
    node->declare_parameter<double>("gripper_hold_torque_nm", 2.0);
    node->declare_parameter<double>("gripper_closed_hold_torque_nm", 0.25);
    node->declare_parameter<double>("gripper_hold_torque_ramp_nm_s", 2.0);
    node->declare_parameter<double>("close_object_margin_rad", 0.01);
    node->declare_parameter<double>("gripper_velocity_limit_rad_s", 1.5);
    node->declare_parameter<double>("gripper_open_velocity_limit_rad_s", 10.0);
    node->declare_parameter<double>("gripper_torque_limit_nm", 2.0);
    node->declare_parameter<double>("soft_close_fast_torque_limit_nm", 4.0);
    node->declare_parameter<double>("soft_close_slow_torque_limit_nm", 2.0);
    node->declare_parameter<double>("soft_close_profile_acceleration_rad_s2", 100.0);
    node->declare_parameter<double>("soft_close_profile_deceleration_rad_s2", 100.0);
    node->declare_parameter<double>("soft_close_closed_tol_rad", 0.005);
    node->declare_parameter<double>("gripper_travel_min_rad", -0.05);
    node->declare_parameter<double>("gripper_travel_max_rad", 0.80);
    node->declare_parameter<bool>("gripper_travel_limits_enabled", true);
    node->declare_parameter<int>("soft_close_fast_duration_ms", 300);
    node->declare_parameter<double>("close_target_lead_rad", 0.04);
    node->declare_parameter<double>("open_target_lead_rad",
                                    node->get_parameter("close_target_lead_rad").as_double());
    node->declare_parameter<double>("close_contact_torque_nm", 0.35);
    node->declare_parameter<double>("close_contact_velocity_rad_s", 0.03);
    node->declare_parameter<double>("close_contact_duration_s", 0.15);
    node->declare_parameter<double>("close_timeout_s", 2.0);
    node->declare_parameter<double>("open_timeout_s", 0.5);
    node->declare_parameter<double>("open_obstruction_tolerance_rad", 0.017453292519943295);
    node->declare_parameter<double>("close_feedback_timeout_s", 0.25);
    node->declare_parameter<int>("joint_state_publish_period_ms", 50);
    node->declare_parameter<int>("health_publish_period_ms", 200);
    node->declare_parameter<int>("md_can_response_timeout_100us", 100);
    node->declare_parameter<int>("md_host_timeout_ms", 20);
    node->declare_parameter<double>("encoder_wrap_period_rad", 0.62831853);
    node->declare_parameter<double>("position_recovery_max_delta_rad", 0.25);
    node->declare_parameter<int>("position_recovery_samples", 3);
    node->declare_parameter<int>("position_recovery_retry_ms", 25);
    node->declare_parameter<bool>("init_devices_zero", false);
    node->declare_parameter<bool>("homing_required", false);
    node->declare_parameter<double>("homing_torque_nm", 1.0);
    node->declare_parameter<double>("homing_damping_nm_s_rad", 0.5);
    node->declare_parameter<double>("homing_torque_limit_nm", 2.0);
    node->declare_parameter<double>("homing_travel_margin_rad", 0.5);
    node->declare_parameter<double>("homing_contact_duration_s", 0.25);
    node->declare_parameter<double>("homing_timeout_s", 2.0);
    node->declare_parameter<bool>("homing_limit_release_time", true);

    candleParams_S params;
    params.data_rate   = node->get_parameter("data_rate").as_string();
    params.bus         = node->get_parameter("bus").as_string();
    params.usb_serial  = node->get_parameter("usb_serial").as_string();
    params.default_qos = node->get_parameter("default_qos").as_string();
    params.joint_name_prefix = node->get_parameter("joint_name_prefix").as_string();
    params.gripper_open_position_rad =
        node->get_parameter("gripper_open_position_rad").as_double();
    params.gripper_closed_position_rad =
        node->get_parameter("gripper_closed_position_rad").as_double();
    params.gripper_impedance_kp = node->get_parameter("gripper_impedance_kp").as_double();
    params.gripper_impedance_kd = node->get_parameter("gripper_impedance_kd").as_double();
    params.gripper_velocity_limit_rad_s =
        node->get_parameter("gripper_velocity_limit_rad_s").as_double();
    params.gripper_open_velocity_limit_rad_s =
        node->get_parameter("gripper_open_velocity_limit_rad_s").as_double();
    params.gripper_torque_limit_nm =
        node->get_parameter("gripper_torque_limit_nm").as_double();
    params.soft_close_slow_torque_limit_nm =
        node->get_parameter("soft_close_slow_torque_limit_nm").as_double();
    params.close.lead = node->get_parameter("close_target_lead_rad").as_double();
    params.close.openLead = node->get_parameter("open_target_lead_rad").as_double();
    params.close.ki = node->get_parameter("gripper_impedance_ki").as_double();
    params.close.holdTorque = node->get_parameter("gripper_hold_torque_nm").as_double();
    params.close.closedHoldTorque = node->get_parameter("gripper_closed_hold_torque_nm").as_double();
    params.close.holdTorqueRate = node->get_parameter("gripper_hold_torque_ramp_nm_s").as_double();
    params.close.objectMargin = node->get_parameter("close_object_margin_rad").as_double();
    params.close.tolerance = node->get_parameter("soft_close_closed_tol_rad").as_double();
    params.close.travelMin = node->get_parameter("gripper_travel_min_rad").as_double();
    params.close.travelMax = node->get_parameter("gripper_travel_max_rad").as_double();
    params.close.travelLimitsEnabled = node->get_parameter("gripper_travel_limits_enabled").as_bool();
    params.close.contactTorque = node->get_parameter("close_contact_torque_nm").as_double();
    params.close.contactVelocity = node->get_parameter("close_contact_velocity_rad_s").as_double();
    params.close.contactDuration = node->get_parameter("close_contact_duration_s").as_double();
    params.close.timeout = node->get_parameter("close_timeout_s").as_double();
    params.close.openTimeout = node->get_parameter("open_timeout_s").as_double();
    params.close.openObstructionTolerance = node->get_parameter("open_obstruction_tolerance_rad").as_double();
    params.close.feedbackTimeout = node->get_parameter("close_feedback_timeout_s").as_double();
    params.close.maxStep = node->get_parameter("joint_state_publish_period_ms").as_int() / 1000.0;
    params.joint_state_publish_period_ms =
        node->get_parameter("joint_state_publish_period_ms").as_int();
    params.health_publish_period_ms =
        node->get_parameter("health_publish_period_ms").as_int();
    params.md_can_response_timeout_100us =
        node->get_parameter("md_can_response_timeout_100us").as_int();
    params.md_host_timeout_ms =
        node->get_parameter("md_host_timeout_ms").as_int();
    params.encoder_wrap_period_rad =
        node->get_parameter("encoder_wrap_period_rad").as_double();
    params.position_recovery_max_delta_rad =
        node->get_parameter("position_recovery_max_delta_rad").as_double();
    params.position_recovery_samples =
        node->get_parameter("position_recovery_samples").as_int();
    params.position_recovery_retry_ms =
        node->get_parameter("position_recovery_retry_ms").as_int();
    params.init_devices_zero = node->get_parameter("init_devices_zero").as_bool();
    params.homing_required = node->get_parameter("homing_required").as_bool();
    params.home.seekTorque = node->get_parameter("homing_torque_nm").as_double();
    params.home.damping = node->get_parameter("homing_damping_nm_s_rad").as_double();
    params.home.torque = node->get_parameter("homing_torque_limit_nm").as_double();
    params.homing_travel_margin_rad =
        node->get_parameter("homing_travel_margin_rad").as_double();
    params.home.contactDuration = node->get_parameter("homing_contact_duration_s").as_double();
    params.home.timeout = node->get_parameter("homing_timeout_s").as_double();
    params.home.limitReleaseTime = node->get_parameter("homing_limit_release_time").as_bool();
    return params;
}

inline std::shared_ptr<mab::Candle> createCandle(const candleParams_S& params)
{
    auto dataRate = mab::CANdleDatarate_E::CAN_DATARATE_1M;
    auto bus      = mab::candleTypes::busTypes_t::USB;

    if (params.data_rate == "2M")
        dataRate = mab::CANdleDatarate_E::CAN_DATARATE_2M;
    else if (params.data_rate == "5M")
        dataRate = mab::CANdleDatarate_E::CAN_DATARATE_5M;
    else if (params.data_rate == "8M")
        dataRate = mab::CANdleDatarate_E::CAN_DATARATE_8M;

    if (params.bus == "SPI")
        bus = mab::candleTypes::busTypes_t::SPI;

    if (bus == mab::candleTypes::busTypes_t::USB)
    {
        if (params.md_host_timeout_ms <= 0)
            throw std::invalid_argument("md_host_timeout_ms must be positive");
        std::unique_ptr<mab::I_CommunicationInterface> rawUsb =
            std::make_unique<mab::USB>(mab::Candle::CANDLE_VID,
                                       mab::Candle::CANDLE_PID,
                                       params.usb_serial);
        std::unique_ptr<mab::I_CommunicationInterface> usb =
            std::make_unique<candle_ros2::detail::HostTimeoutBoundedInterface>(
                std::move(rawUsb),
                static_cast<u32>(params.md_host_timeout_ms));
        if (usb->connect() != mab::I_CommunicationInterface::Error_t::OK)
            throw std::runtime_error("Could not connect selected USB device!");
        return std::shared_ptr<mab::Candle>(
            mab::attachCandle(dataRate, std::move(usb)));
    }

    return std::shared_ptr<mab::Candle>(mab::attachCandle(dataRate, bus));
}
