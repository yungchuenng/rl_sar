#include <rclcpp/rclcpp.hpp>
#include <yw_robot_msgs/msg/robot_command.hpp>
#include <yw_robot_msgs/msg/robot_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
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
#include "joint_state_adapter.hpp"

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
    const bool joint_mode = argc == 3 && std::string(argv[2]) == "joint_states";
    if (argc != 2 && !joint_mode) return 2;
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
        std::string source_arg = joint_mode ? "use_joint_states:=true" : "use_joint_states:=false";
        std::string sync_arg = joint_mode ? "simulation_sync:=true" : "simulation_sync:=false";
        char *child_args[] = {argv[1], const_cast<char *>("--ros-args"),
            const_cast<char *>("-r"), ns_arg.data(), const_cast<char *>("-p"),
            const_cast<char *>("keyboard:=false"), const_cast<char *>("-p"), source_arg.data(),
            const_cast<char *>("-p"), sync_arg.data(), nullptr};
        posix_spawn_file_actions_t actions;
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, joint_mode ? "rl_sim_joint.log" : "rl_sim_smoke.log", O_WRONLY | O_CREAT | O_TRUNC, 0600);
        posix_spawn_file_actions_adddup2(&actions, STDOUT_FILENO, STDERR_FILENO);
        const int spawn_result = posix_spawn(&child.pid, argv[1], &actions, nullptr, child_args, environ);
        posix_spawn_file_actions_destroy(&actions);
        require(spawn_result == 0, "Cannot start rl_sim");

        rclcpp::init(0, nullptr);
        auto node = std::make_shared<rclcpp::Node>("interface_test", ns);
        auto state_pub = node->create_publisher<yw_robot_msgs::msg::RobotState>("robot_joint_controller/state", rclcpp::SensorDataQoS());
        auto imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("sim/imu", rclcpp::SensorDataQoS());
        auto start = node->create_client<std_srvs::srv::Trigger>("rl_sim_node/start_policy");
        size_t received = 0;
        yw_robot_msgs::msg::RobotCommand latest;
        auto commands = node->create_subscription<yw_robot_msgs::msg::RobotCommand>(
            "robot_joint_controller/command", rclcpp::QoS(1),
            [&](yw_robot_msgs::msg::RobotCommand::ConstSharedPtr message) { latest = *message; ++received; });
        yw_robot_msgs::msg::RobotState state;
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
        if (joint_mode)
        {
            JointStateAdapter adapter({"hip", "wheel"});
            sensor_msgs::msg::JointState shuffled;
            shuffled.name = {"wheel", "hip"};
            shuffled.position = {1.0, 2.0};
            shuffled.velocity = {-3.0, 4.0};
            shuffled.effort = {5.0, -6.0};
            state.motor_state.resize(2);
            require(adapter.Update(shuffled, state), "Shuffled feedback rejected");
            const auto &hip = state.motor_state[0];
            const auto &wheel = state.motor_state[1];
            require(hip.q == 2 && hip.dq == 4 && hip.tau_est == -6 &&
                wheel.q == 1 && wheel.dq == -3 && wheel.tau_est == 5, "Joint field mapping incorrect");
            shuffled.position.front() = 9.0;
            shuffled.name.back() = "unknown";
            require(!adapter.Update(shuffled, state) && wheel.q == 1, "Partial update on invalid name");
            auto joints = node->create_publisher<sensor_msgs::msg::JointState>("sim/joint_states", rclcpp::SensorDataQoS());
            require(wait_for([&] { return commands->get_publisher_count() && joints->get_subscription_count() &&
                imu_pub->get_subscription_count(); }, 10s), "JointState or IMU discovery failed");
            require(!state_pub->get_subscription_count(), "Both state sources subscribed");
            sensor_msgs::msg::JointState sample;
            for (const std::string leg : {"RL", "RR", "FL", "FR"})
                for (const std::string part : {"foot", "calf", "thigh", "hip"})
                    sample.name.push_back(leg + "_" + part + "_joint");
            sample.position.resize(sample.name.size());
            sample.velocity.resize(sample.name.size());
            sample.effort.resize(sample.name.size());
            auto send = [&] { sample.header.stamp = node->now(); joints->publish(sample); };
            pump(200ms);
            send();
            pump(15ms);
            require(received == 0, "Command without IMU");
            imu_pub->publish(imu);
            require(wait_for([&] { return received == 1; }, 1s), "Joint-first pair stalled");
            received = 0;
            publish_imu = true;
            pump(30ms);
            require(received == 0, "Reused a consumed joint sample");
            sample.effort.clear();
            send();
            pump(50ms);
            require(received == 0, "Missing effort accepted");
            sample.effort.resize(sample.name.size());
            sample.velocity.front() = NAN;
            send();
            pump(50ms);
            require(received == 0, "Nonfinite velocity accepted");
            sample.velocity.front() = 0.0;
            sample.name.front() = sample.name.back();
            send();
            pump(50ms);
            require(received == 0, "Duplicate joint accepted");
            sample.name.front() = "RL_foot_joint";
            sample.header.stamp = node->now() - rclcpp::Duration::from_seconds(1.0);
            joints->publish(sample);
            pump(50ms);
            require(received == 0, "Stale joint timestamp accepted");
            publish_imu = false;
            pump(10ms);
            send();
            require(wait_for([&] { return received > 0; }, 1s), "No command for valid joints");
            send();
            pump(150ms);
            require(received == 1 && latest.motor_command.size() == sample.name.size(), "Expected one control tick");
            imu_pub->publish(imu);
            pump(200ms);
            send();
            pump(50ms);
            require(received == 1, "Stale IMU accepted");
            std::cout << "PASS: alternative joint feedback, validation, synchronized control and IMU timeout\n";
            executor.remove_node(node);
            rclcpp::shutdown();
            return 0;
        }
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