#include "sfg_go2_hardware_interface/locomotion_controller.hpp"

#include <cmath>

#include "sfg_utils/fqn/ros_fqn_builder.hpp"

namespace sfg_go2_hardware_interface
{
    LocomotionController::LocomotionController(const rclcpp::NodeOptions &options) : LocomotionControllerBase("locomotion_controller", options)
    {
        // Declare and retrieve ROS parameters.
        m_network_interface = declare_parameter<std::string>(
            "network_interface",
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("The name of the network interface to use for communication with the robot."));

        m_client_timeout = declare_parameter(
            "client_timeout",
            10.0f,
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description("Timeout for the SportClient in seconds."));

        m_min_in_place_yaw_rate = declare_parameter(
            "min_in_place_yaw_rate",
            0.6,
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description(
                    "Minimum absolute yaw rate in [rad/s] sent to the robot while it is not translating. "
                    "The Go2 does not execute smaller yaw rates when turning in place. Set to 0 to disable."));

        m_min_walking_speed = declare_parameter(
            "min_walking_speed",
            0.1,
            rcl_interfaces::msg::ParameterDescriptor()
                .set__description(
                    "Minimum planar speed |(vx, vy)| in [m/s] sent to the robot while it is translating. The Go2 does not "
                    "start walking below this speed. The direction of travel is preserved. Set to 0 to disable."));

        unitree::robot::ChannelFactory::Instance()->Init(0, m_network_interface);
        m_sport_mode_state_subscriber = std::make_shared<unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>>("rt/sportmodestate");
        m_sport_mode_state_subscriber->InitChannel(std::bind(&LocomotionController::sport_mode_state_callback, this, std::placeholders::_1));

        m_sport_client = std::make_unique<unitree::robot::go2::SportClient>();
        m_sport_client->SetTimeout(m_client_timeout);
        m_sport_client->Init();
        m_sport_client->AutoRecoverSet(false);

        RCLCPP_INFO(get_logger(), "Started locomotion controller.");
    }

    void LocomotionController::arm()
    {
        m_sport_client->RecoveryStand();
    }

    void LocomotionController::disarm()
    {
        m_sport_client->StandDown();
    }

    void LocomotionController::emergency_stop()
    {
        m_sport_client->Damp();
    }

    void LocomotionController::apply_cmd(const geometry_msgs::msg::TwistStamped &cmd)
    {
        auto linear_x = cmd.twist.linear.x;
        auto linear_y = cmd.twist.linear.y;
        auto yaw_rate = cmd.twist.angular.z;

        // The Go2 does not start walking at very small speeds, so raise the planar speed to the minimum. The vector is
        // scaled as a whole to preserve the direction of travel (raising each axis separately would amplify small
        // sideways components and make the robot drift).
        const auto planar_speed = std::hypot(linear_x, linear_y);

        if (planar_speed > 0.0 && planar_speed < m_min_walking_speed)
        {
            const auto scale = m_min_walking_speed / planar_speed;
            linear_x *= scale;
            linear_y *= scale;
        }

        // The Go2 ignores small yaw rates when turning in place, so raise them to the minimum. While translating,
        // small yaw rates are executed fine and must stay untouched (raising them there makes the robot walk in circles).
        // The base class already zeroes values inside the dead band, so exact comparisons with 0 are fine here.
        const auto is_translating = cmd.twist.linear.x != 0.0 || cmd.twist.linear.y != 0.0;

        if (!is_translating && yaw_rate != 0.0 && std::abs(yaw_rate) < m_min_in_place_yaw_rate)
        {
            yaw_rate = std::copysign(m_min_in_place_yaw_rate, yaw_rate);
        }

        if (auto error = m_sport_client->Move(linear_x, linear_y, yaw_rate))
        {
            throw std::runtime_error("The underlying driver returned an error code of '" + std::to_string(error) + "'.");
        }
    }

    void LocomotionController::sport_mode_state_callback(const void *msg)
    {
        std::lock_guard lock(m_last_sport_mode_state_mutex);
        m_last_sport_mode_state = *static_cast<const unitree_go::msg::dds_::SportModeState_ *>(msg);

        const auto &position = m_last_sport_mode_state->position();
        const auto &orientation = m_last_sport_mode_state->imu_state().quaternion();
        const auto &velocity = m_last_sport_mode_state->velocity();

        geometry_msgs::msg::PoseWithCovariance pose;
        pose.pose.position.x = position[0];
        pose.pose.position.y = position[1];
        pose.pose.position.z = position[2];
        pose.pose.orientation.x = orientation[1];
        pose.pose.orientation.y = orientation[2];
        pose.pose.orientation.z = orientation[3];
        pose.pose.orientation.w = orientation[0];
        geometry_msgs::msg::TwistWithCovariance twist;
        twist.twist.linear.x = velocity[0];
        twist.twist.linear.y = velocity[1];
        twist.twist.linear.z = velocity[2];
        twist.twist.angular.z = static_cast<double>(m_last_sport_mode_state->yaw_speed());

        try_publish_odometry(now(), pose, twist);
    }
}