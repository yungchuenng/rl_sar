#include <rclcpp/rclcpp.hpp>
#include <robot_msgs/msg/robot_command.hpp>
#include <robot_msgs/msg/robot_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fcntl.h>
#include <iostream>
#include <spawn.h>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>
#include "fsm.hpp"

extern char **environ;
using namespace std::chrono_literals;

void require(bool condition, const std::string &message)
{
    if (!condition) throw std::runtime_error(message);
}

struct ChildProcess
{
    pid_t pid = -1;
    ~ChildProcess()
    {
        if (pid > 0)
        {
            kill(pid, SIGINT);
            waitpid(pid, nullptr, 0);
        }
    }
};

class TestState : public FSMState
{
public:
    explicit TestState(const std::string &name) : FSMState(name) {}
    void Enter() override {}
    void Run() override {}
    void Exit() override {}
};

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    ChildProcess child;
    try
    {
        FSM transition_test;
        transition_test.AddState(std::make_shared<TestState>("passive"));
        transition_test.AddState(std::make_shared<TestState>("policy"));
        transition_test.SetInitialState("passive");
        transition_test.RequestStateChange("policy");
        transition_test.RequestStateChange("passive");
        transition_test.Run();
        require(transition_test.current_state_->GetStateName() == "passive", "Passive request did not cancel pending policy startup");

        const std::string ns = "/rl_sar_test_" + std::to_string(getpid());
        std::string ns_arg = "__ns:=" + ns;
        char *child_args[] = {argv[1], const_cast<char *>("--ros-args"),
            const_cast<char *>("-r"), ns_arg.data(), const_cast<char *>("-p"),
            const_cast<char *>("keyboard:=false"), nullptr};
        posix_spawn_file_actions_t actions;
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "rl_sim_smoke.log", O_WRONLY | O_CREAT | O_TRUNC, 0600);
        posix_spawn_file_actions_adddup2(&actions, STDOUT_FILENO, STDERR_FILENO);
        const int spawn_result = posix_spawn(&child.pid, argv[1], &actions, nullptr, child_args, environ);
        posix_spawn_file_actions_destroy(&actions);
        require(spawn_result == 0, "Cannot start rl_sim");

        rclcpp::init(0, nullptr);
        auto node = std::make_shared<rclcpp::Node>("interface_test", ns);
        auto state_pub = node->create_publisher<robot_msgs::msg::RobotState>("robot_joint_controller/state", rclcpp::SensorDataQoS());
        auto imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("sim/imu", rclcpp::SensorDataQoS());
        auto start = node->create_client<std_srvs::srv::Trigger>("rl_sim_node/start_policy");
        size_t received = 0;
        robot_msgs::msg::RobotCommand latest;
        auto commands = node->create_subscription<robot_msgs::msg::RobotCommand>(
            "robot_joint_controller/command", rclcpp::QoS(1),
            [&](robot_msgs::msg::RobotCommand::ConstSharedPtr message) { latest = *message; ++received; });
        robot_msgs::msg::RobotState state;
        sensor_msgs::msg::Imu imu;
        imu.orientation.w = 1.0;
        bool publish_state = false;
        bool publish_imu = false;
        auto timer = node->create_wall_timer(5ms, [&] {
            if (publish_state) state_pub->publish(state);
            if (publish_imu) imu_pub->publish(imu);
        });
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        auto pump = [&](std::chrono::milliseconds duration) {
            const auto until = std::chrono::steady_clock::now() + duration;
            while (std::chrono::steady_clock::now() < until) executor.spin_once(5ms);
        };
        auto wait_for = [&](const auto &condition, std::chrono::milliseconds timeout) {
            const auto until = std::chrono::steady_clock::now() + timeout;
            while (!condition() && std::chrono::steady_clock::now() < until) executor.spin_once(5ms);
            return condition();
        };
        require(wait_for([&] { return start->service_is_ready() && commands->get_publisher_count() > 0 &&
            state_pub->get_subscription_count() > 0 && imu_pub->get_subscription_count() > 0; }, 15s),
            "ROS discovery failed; inspect rl_sim_smoke.log");
        pump(200ms);
        require(received == 0, "Commands published before feedback");
        auto rejected = start->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        require(wait_for([&] { return rejected.wait_for(0s) == std::future_status::ready; }, 2s), "Service timed out");
        require(!rejected.get()->success, "Policy accepted without feedback");

        publish_state = publish_imu = true;
        state.motor_state.resize(15);
        pump(250ms);
        require(received == 0, "Short state array accepted");
        state.motor_state.resize(16);
        for (size_t joint = 0; joint < 12; ++joint)
            state.motor_state[joint].q = joint % 3 == 1 ? 0.8f : (joint % 3 == 2 ? -1.5f : 0.0f);
        require(wait_for([&] { return received > 5; }, 2s), "No commands with valid feedback");
        require(latest.motor_command.size() == 16 && latest.motor_command[0].kp == 0.0f,
            "Expected 16 passive commands");

        auto accepted = start->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        require(wait_for([&] { return accepted.wait_for(0s) == std::future_status::ready; }, 2s), "Service timed out");
        require(accepted.get()->success, "Policy request rejected with valid feedback");
        require(wait_for([&] { return latest.motor_command.size() == 16 && latest.motor_command[0].kp == 20.0f; }, 10s),
            "Go2W TorchScript inference did not produce commands; inspect rl_sim_smoke.log");
        for (size_t joint = 0; joint < 16; ++joint)
        {
            const auto &command = latest.motor_command[joint];
            require(std::isfinite(command.q) && std::isfinite(command.dq) && command.tau == 0.0f,
                "Invalid hybrid command");
            require(command.kd == 0.5f && command.kp == (joint < 12 ? 20.0f : 0.0f), "Incorrect leg/wheel gains");
            if (joint < 12) require(command.dq == 0.0f, "Leg command must be position controlled");
        }

        publish_state = false;
        pump(250ms);
        const auto after_timeout = received;
        pump(200ms);
        require(received == after_timeout, "Commands continued after state timeout");
        publish_state = true;
        require(wait_for([&] { return received > after_timeout; }, 2s), "Feedback recovery failed");
        require(latest.motor_command[0].kp == 0.0f, "Recovery must enter passive, not resume policy");

        publish_imu = false;
        pump(250ms);
        const auto after_imu_timeout = received;
        pump(150ms);
        require(received == after_imu_timeout, "Commands continued after IMU timeout");
        publish_imu = true;
        require(wait_for([&] { return received > after_imu_timeout; }, 2s), "IMU recovery failed");

        imu.orientation.w = 0.0;
        pump(150ms);
        const auto after_bad_imu = received;
        pump(150ms);
        require(received == after_bad_imu, "Zero quaternion accepted");
        std::cout << "PASS: namespaced startup, malformed feedback, TorchScript inference, hybrid commands, watchdog and passive recovery\n";
        executor.remove_node(node);
        rclcpp::shutdown();
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        if (rclcpp::ok()) rclcpp::shutdown();
        return 1;
    }
}