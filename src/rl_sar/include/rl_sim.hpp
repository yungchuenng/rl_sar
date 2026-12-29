/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef RL_SIM_HPP
#define RL_SIM_HPP

// #define PLOT
// #define CSV_LOGGER

#include "rl_sdk.hpp"
#include "observation_buffer.hpp"
#include "inference_runtime.hpp"
#include "loop.hpp"
#include "fsm_all.hpp"

#include <csignal>
#include <vector>
#include <string>
#include <cstdlib>
#include <unistd.h>
#include <sys/wait.h>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include "joint_state_adapter.hpp"

#include "yw_robot_msgs/msg/robot_command.hpp"
#include "yw_robot_msgs/msg/robot_state.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "matplotlibcpp.h"
namespace plt = matplotlibcpp;

class RL_Sim : public RL
{
public:
    RL_Sim(int argc, char **argv);
    ~RL_Sim();

    std::shared_ptr<rclcpp::Node> ros2_node;

private:
    // rl functions
    std::vector<float> Forward() override;
    void GetState(RobotState<float> *state) override;
    void SetCommand(const RobotCommand<float> *command) override;
    void RunModel();
    void RobotControl();

    // loop
    std::shared_ptr<LoopFunc> loop_keyboard;
    std::shared_ptr<LoopFunc> loop_control;
    std::shared_ptr<LoopFunc> loop_rl;
    std::shared_ptr<LoopFunc> loop_plot;

    // plot
    const int plot_size = 100;
    std::vector<int> plot_t;
    std::vector<std::vector<float>> plot_real_joint_pos, plot_target_joint_pos;
    void Plot();

    // ros interface
    std::string ros_namespace;
    sensor_msgs::msg::Imu imu;
    geometry_msgs::msg::Twist cmd_vel;
    sensor_msgs::msg::Joy joy_msg;
    yw_robot_msgs::msg::RobotCommand robot_command_publisher_msg;
    yw_robot_msgs::msg::RobotState robot_state_subscriber_msg;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscriber;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscriber;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr sim_pause_physics_client;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr sim_unpause_physics_client;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr sim_reset_world_client;
    rclcpp::Publisher<yw_robot_msgs::msg::RobotCommand>::SharedPtr robot_command_publisher;
    rclcpp::Subscription<yw_robot_msgs::msg::RobotState>::SharedPtr robot_state_subscriber;
    rclcpp::TimerBase::SharedPtr control_timer;
    rclcpp::TimerBase::SharedPtr keyboard_timer;
    std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> state_services;
    std::chrono::steady_clock::time_point state_received_at{}, imu_received_at{}, cmd_received_at{};
    std::mutex feedback_mutex, control_mutex;
    bool state_received = false, imu_received = false;
    bool joint_pending = false, imu_pending = false;
    bool use_sim_services = false;
    bool use_cmd_vel = true;
    double feedback_timeout = 0.1, cmd_vel_timeout = 0.5;
    int inference_tick = 0;
    bool simulation_sync = false;
    bool use_joint_states = false;
    std::unique_ptr<JointStateAdapter> joint_adapter;
    bool CmdVelFresh() const;
    bool FeedbackReady() const;
    /** @brief Consume a fresh split feedback pair while holding feedback_mutex. */
    bool TakeFeedbackPair();
    /** @brief Validate a split sensor timestamp against the ROS node clock. */
    bool SensorStampFresh(const builtin_interfaces::msg::Time &stamp) const;
    // void ControlTick();
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void robotStateCallback(const yw_robot_msgs::msg::RobotState::SharedPtr msg);
    /** @brief Map named positions, velocities and efforts into the controller's motor order. */
    void jointStateCallback(sensor_msgs::msg::JointState::ConstSharedPtr msg);
    void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg);

    // others
    std::string sim_model_name;
    std::map<std::string, float> joint_positions;
    std::map<std::string, float> joint_velocities;
    std::map<std::string, float> joint_efforts;
    void StartJointController(const std::string& ros_namespace, const std::vector<std::string>& names);
};

#endif // RL_SIM_HPP
