/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_sim.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

RL_Sim::RL_Sim(int argc, char **argv)
{
    ros2_node = std::make_shared<rclcpp::Node>("rl_sim_node");
    auto device = ros2_node->declare_parameter<std::string>("inference_device", "cpu");
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    for (size_t index = 1; index < args.size(); ++index)
    {
        if (args[index] == "--device")
        {
            if (++index == args.size())
                throw std::invalid_argument("--device requires cpu, gpu, cuda:0 or auto");
            device = args[index];
        }
        else if (args[index].rfind("--device=", 0) == 0)
        {
            device = args[index].substr(9);
        }
    }
    this->inference_device = InferenceRuntime::resolve_device(device);
    RCLCPP_INFO(ros2_node->get_logger(), "Torch inference device: %s",
                inference_device == InferenceRuntime::Device::GPU ? "cuda:0" : "cpu");
    this->ang_vel_axis = "body";
    this->ros_namespace = ros2_node->get_namespace();
    this->robot_name = ros2_node->declare_parameter<std::string>("robot_name", "go2w");
    this->policy_dir = ros2_node->declare_parameter<std::string>("policy_dir",
        ament_index_cpp::get_package_share_directory("rl_sar") + "/policy");
    this->use_sim_services = ros2_node->declare_parameter("use_sim_services", false);
    this->use_cmd_vel = ros2_node->declare_parameter("use_cmd_vel", true);
    this->feedback_timeout = ros2_node->declare_parameter("feedback_timeout", 0.1);
    this->cmd_vel_timeout = ros2_node->declare_parameter("cmd_vel_timeout", 0.5);
    if (!std::isfinite(feedback_timeout) || feedback_timeout <= 0.0 ||
        !std::isfinite(cmd_vel_timeout) || cmd_vel_timeout <= 0.0)
    {
        throw std::invalid_argument("Feedback and command timeouts must be finite and positive");
    }

    // read params from yaml
    this->ReadYaml(this->robot_name, "base.yaml");
    simulation_sync = ros2_node->declare_parameter("simulation_sync", false);
    if (simulation_sync && (robot_name != "go2w" || params.Get<float>("dt") != 0.005f ||
                         params.Get<int>("decimation") != 4))
        throw std::invalid_argument("simulation_sync requires Go2W with dt=0.005 and decimation=4");
    const int dofs = this->params.Get<int>("num_of_dofs");
    const auto mapping = this->params.Get<std::vector<int>>("joint_mapping");
    auto sorted_mapping = mapping;
    std::sort(sorted_mapping.begin(), sorted_mapping.end());
    if (dofs <= 0 || static_cast<int>(mapping.size()) != dofs ||
        this->params.Get<float>("dt") <= 0 || this->params.Get<int>("decimation") <= 0)
    {
        throw std::runtime_error("Invalid robot dimensions or control period");
    }
    for (int joint = 0; joint < dofs; ++joint)
    {
        if (sorted_mapping[joint] != joint) throw std::runtime_error("joint_mapping must be a permutation");
    }

    // auto load FSM by robot_name
    if (FSMManager::GetInstance().IsTypeSupported(this->robot_name))
    {
        auto fsm_ptr = FSMManager::GetInstance().CreateFSM(this->robot_name, this);
        if (fsm_ptr)
        {
            this->fsm = *fsm_ptr;
        }
    }
    else
    {
        throw std::runtime_error("No FSM registered for robot: " + this->robot_name);
    }

    // init robot
    this->robot_command_publisher_msg.motor_command.resize(this->params.Get<int>("num_of_dofs"));
    this->robot_state_subscriber_msg.motor_state.resize(this->params.Get<int>("num_of_dofs"));
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));
    this->InitOutputs();
    this->InitControl();

    if (ros2_node->declare_parameter("start_joint_controller", false))
        this->StartJointController(this->ros_namespace, this->params.Get<std::vector<std::string>>("joint_names"));
    // publisher
    this->robot_command_publisher = ros2_node->create_publisher<yw_robot_msgs::msg::RobotCommand>(
        "robot_joint_controller/command", rclcpp::QoS(1).reliable());

    // subscriber
    this->cmd_vel_subscriber = ros2_node->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(1),
        [this] (const geometry_msgs::msg::Twist::SharedPtr msg) {this->cmdVelCallback(msg);}
    );
    this->joy_subscriber = ros2_node->create_subscription<sensor_msgs::msg::Joy>(
        "joy", rclcpp::SensorDataQoS().keep_last(1),
        [this] (const sensor_msgs::msg::Joy::SharedPtr msg) {this->joyCallback(msg);}
    );
    use_joint_states = ros2_node->declare_parameter("use_joint_states", false);
    if (!simulation_sync || use_joint_states)
    {
        this->imu_subscriber = ros2_node->create_subscription<sensor_msgs::msg::Imu>(
            "sim/imu", rclcpp::SensorDataQoS().keep_last(1), [this] (const sensor_msgs::msg::Imu::SharedPtr msg) {this->imuCallback(msg);}
        );
    }
    if (use_joint_states)
    {
        const auto names = params.Get<std::vector<std::string>>("joint_names");
        if (names.size() != mapping.size())
            throw std::invalid_argument("joint_names must contain one name per motor");
        joint_adapter = std::make_unique<JointStateAdapter>(names);
        joint_state_subscriber = ros2_node->create_subscription<sensor_msgs::msg::JointState>(
            "sim/joint_states", rclcpp::SensorDataQoS().keep_last(1),
            [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { jointStateCallback(msg); });
    }
    else
    {
        rclcpp::QoS state_qos = rclcpp::SensorDataQoS().keep_last(1);
        // if (simulation_sync) state_qos.reliable().transient_local();
        // if (simulation_sync) state_qos.best_effort().transient_local();
        robot_state_subscriber = ros2_node->create_subscription<yw_robot_msgs::msg::RobotState>(
            "robot_joint_controller/state", state_qos,
            [this](yw_robot_msgs::msg::RobotState::SharedPtr msg) { robotStateCallback(msg); });
    }

    // service
    if (use_sim_services)
    {
        this->sim_pause_physics_client = ros2_node->create_client<std_srvs::srv::Empty>("pause_physics");
        this->sim_unpause_physics_client = ros2_node->create_client<std_srvs::srv::Empty>("unpause_physics");
        this->sim_reset_world_client = ros2_node->create_client<std_srvs::srv::Empty>("reset_world");
    }
    for (const auto &entry : std::vector<std::pair<std::string, std::string>>{
        {"stand_up", "RLFSMStateGetUp"}, {"start_policy", "RLFSMStateRLLocomotion"},
        {"passive", "RLFSMStatePassive"}})
    {
        state_services.push_back(ros2_node->create_service<std_srvs::srv::Trigger>(
            "~/" + entry.first,
            [this, state_name = entry.second](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                            std::shared_ptr<std_srvs::srv::Trigger::Response> response)
            {
                std::unique_lock<std::mutex> lock(control_mutex, std::try_to_lock);
                response->success = lock.owns_lock() && FeedbackReady() && simulation_running;
                response->message = response->success ? "State transition requested" : "Fresh joint/IMU feedback and running control required";
                if (response->success) this->fsm.RequestStateChange(state_name);
            }));
    }

    // loop of original code
    // control_timer = ros2_node->create_wall_timer(
    //     std::chrono::duration<double>(this->params.Get<float>("dt")), [this] { ControlTick(); });
    // if (ros2_node->declare_parameter("keyboard", true) && isatty(STDIN_FILENO))
    //     keyboard_timer = ros2_node->create_wall_timer(std::chrono::milliseconds(50), [this] { KeyboardInterface(); });
    // this->loop_control = std::make_shared<LoopFunc>("loop_control", this->params.Get<float>("dt"), std::bind(&RL_Sim::RobotControl, this));
    // this->loop_rl = std::make_shared<LoopFunc>("loop_rl", this->params.Get<float>("dt") * this->params.Get<int>("decimation"), std::bind(&RL_Sim::RunModel, this));
    // this->loop_control->start();
    // this->loop_rl->start();

    // // keyboard
    // this->loop_keyboard = std::make_shared<LoopFunc>("loop_keyboard", 0.05, std::bind(&RL_Sim::KeyboardInterface, this));
    // this->loop_keyboard->start();

    if (!simulation_sync)
    {
        this->loop_control = std::make_shared<LoopFunc>(
            "loop_control", this->params.Get<float>("dt"), std::bind(&RL_Sim::RobotControl, this));
        this->loop_rl = std::make_shared<LoopFunc>(
            "loop_rl", this->params.Get<float>("dt") * this->params.Get<int>("decimation"),
            [this] {
                std::lock_guard<std::mutex> lock(control_mutex);
                RunModel();
            });
        this->loop_control->start();
        this->loop_rl->start();
    }
    else
    {
        control_timer = ros2_node->create_wall_timer(std::chrono::milliseconds(50), [this] {
            if (!simulation_running && (control.current_keyboard == Input::Keyboard::Enter ||
                                        control.current_gamepad == Input::Gamepad::RB_X))
            {
                simulation_running = true;
                control.ClearInput();
                SetCommand(&robot_command);
            }
        });
    }

    if (ros2_node->declare_parameter("keyboard", true) &&
        isatty(STDIN_FILENO))
    {
        if (simulation_sync)
            keyboard_timer = ros2_node->create_wall_timer(std::chrono::milliseconds(50), [this] { KeyboardInterface(); });
        else
        {
            this->loop_keyboard = std::make_shared<LoopFunc>(
                "loop_keyboard", 0.05,
                std::bind(&RL_Sim::KeyboardInterface, this));
            this->loop_keyboard->start();
        }
    }

    // suggested control tick method to ensure higher running frequency
    // control_timer = ros2_node->create_wall_timer(
    //     std::chrono::duration<double>(this->params.Get<float>("dt")),
    //     [this] { ControlTick(); });

    // if (ros2_node->declare_parameter("keyboard", true) && isatty(STDIN_FILENO))
    // {
    //     keyboard_timer = ros2_node->create_wall_timer(
    //         std::chrono::milliseconds(50),
    //         [this] { KeyboardInterface(); });
    // }

#ifdef PLOT
    this->plot_t = std::vector<int>(this->plot_size, 0);
    this->plot_real_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    this->plot_target_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    for (auto &vector : this->plot_real_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    for (auto &vector : this->plot_target_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    this->loop_plot = std::make_shared<LoopFunc>("loop_plot", 0.001, std::bind(&RL_Sim::Plot, this));
    this->loop_plot->start();
#endif
#ifdef CSV_LOGGER
    this->CSVInit(this->robot_name);
#endif

    std::cout << LOGGER::INFO << "RL_Sim start" << std::endl;
}

RL_Sim::~RL_Sim()
{
    if (this->loop_keyboard) this->loop_keyboard->shutdown();
    if (this->loop_control) this->loop_control->shutdown();
    if (this->loop_rl) this->loop_rl->shutdown();
#ifdef PLOT
    this->loop_plot->shutdown();
#endif
    std::cout << LOGGER::INFO << "RL_Sim exit" << std::endl;
}

bool RL_Sim::FeedbackReady() const
{
    const auto now = std::chrono::steady_clock::now();
    return state_received && imu_received &&
        std::chrono::duration<double>(now - state_received_at).count() <= feedback_timeout &&
        std::chrono::duration<double>(now - imu_received_at).count() <= feedback_timeout;
}

// void RL_Sim::ControlTick()
// {
//     if (!FeedbackReady())
//     {
//         rl_init_done = false;
//         output_dof_pos_queue.clear();
//         output_dof_vel_queue.clear();
//         output_dof_tau_queue.clear();
//         fsm.RequestStateChange("RLFSMStatePassive");
//         RCLCPP_WARN_THROTTLE(ros2_node->get_logger(), *ros2_node->get_clock(), 2000,
//             "Waiting for fresh, valid joint state and IMU; commands suppressed");
//         return;
//     }
//     if (std::chrono::duration<double>(std::chrono::steady_clock::now() - cmd_received_at).count() > cmd_vel_timeout)
//         cmd_vel = geometry_msgs::msg::Twist();
//     try
//     {
//         RobotControl();
//         if (++inference_tick >= params.Get<int>("decimation"))
//         {
//             inference_tick = 0;
//             RunModel();
//         }
//     }
//     catch (const std::exception &error)
//     {
//         rl_init_done = false;
//         fsm.RequestStateChange("RLFSMStatePassive");
//         RCLCPP_ERROR(ros2_node->get_logger(), "Control failed: %s", error.what());
//     }
// }

void RL_Sim::StartJointController(const std::string& ros_namespace, const std::vector<std::string>& names)
{
    const char* ros_distro = std::getenv("ROS_DISTRO");
    std::string spawner = (ros_distro && std::string(ros_distro) == "foxy") ? "spawner.py" : "spawner";

    std::filesystem::path tmp_path = std::filesystem::temp_directory_path() / "robot_joint_controller_params.yaml";
    {
        std::ofstream tmp_file(tmp_path);
        if (!tmp_file)
        {
            throw std::runtime_error("Failed to create temporary parameter file");
        }

        tmp_file << "/robot_joint_controller:\n";
        tmp_file << "    ros__parameters:\n";
        tmp_file << "        joints:\n";
        for (const auto& name : names)
        {
            tmp_file << "            - " << name << "\n";
        }
    }

    pid_t pid = fork();
    if (pid == 0)
    {
        std::string cmd = "ros2 run controller_manager " + spawner + " robot_joint_controller ";
        cmd += "-p " + tmp_path.string() + " ";
        // cmd += " > /dev/null 2>&1";  // Comment this line to see the output
        execlp("sh", "sh", "-c", cmd.c_str(), nullptr);
        exit(1);
    }
    else if (pid > 0)
    {
        int status;
        waitpid(pid, &status, 0);

        if (WIFEXITED(status) && WEXITSTATUS(status) != 0)
        {
            throw std::runtime_error("Failed to start joint controller");
        }

        std::filesystem::remove(tmp_path);
    }
    else
    {
        throw std::runtime_error("fork() failed");
    }
}

void RL_Sim::GetState(RobotState<float> *state)
{
    const auto &orientation = this->imu.orientation;
    const auto &angular_velocity = this->imu.angular_velocity;

    state->imu.quaternion[0] = orientation.w;
    state->imu.quaternion[1] = orientation.x;
    state->imu.quaternion[2] = orientation.y;
    state->imu.quaternion[3] = orientation.z;

    state->imu.gyroscope[0] = angular_velocity.x;
    state->imu.gyroscope[1] = angular_velocity.y;
    state->imu.gyroscope[2] = angular_velocity.z;

    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        state->motor_state.q[i] = this->robot_state_subscriber_msg.motor_state[this->params.Get<std::vector<int>>("joint_mapping")[i]].q;
        state->motor_state.dq[i] = this->robot_state_subscriber_msg.motor_state[this->params.Get<std::vector<int>>("joint_mapping")[i]].dq;
        state->motor_state.tau_est[i] = this->robot_state_subscriber_msg.motor_state[this->params.Get<std::vector<int>>("joint_mapping")[i]].tau_est;
    }
}

void RL_Sim::SetCommand(const RobotCommand<float> *command)
{
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        this->robot_command_publisher_msg.motor_command[this->params.Get<std::vector<int>>("joint_mapping")[i]].q = command->motor_command.q[i];
        this->robot_command_publisher_msg.motor_command[this->params.Get<std::vector<int>>("joint_mapping")[i]].dq = command->motor_command.dq[i];
        this->robot_command_publisher_msg.motor_command[this->params.Get<std::vector<int>>("joint_mapping")[i]].kp = command->motor_command.kp[i];
        this->robot_command_publisher_msg.motor_command[this->params.Get<std::vector<int>>("joint_mapping")[i]].kd = command->motor_command.kd[i];
        this->robot_command_publisher_msg.motor_command[this->params.Get<std::vector<int>>("joint_mapping")[i]].tau = command->motor_command.tau[i];
    }

    this->robot_command_publisher->publish(this->robot_command_publisher_msg);
}

void RL_Sim::RobotControl()
{
    std::unique_lock<std::mutex> control_lock(control_mutex, std::defer_lock);
    if (!simulation_sync) control_lock.lock();
    {
        std::lock_guard<std::mutex> lock(feedback_mutex);
        if (!simulation_sync && !FeedbackReady())
        {
            rl_init_done = false;
            output_dof_pos_queue.clear();
            output_dof_vel_queue.clear();
            output_dof_tau_queue.clear();
            fsm.RequestStateChange("RLFSMStatePassive");
            RCLCPP_WARN_THROTTLE(ros2_node->get_logger(), *ros2_node->get_clock(), 2000,
                "Waiting for fresh joint and IMU feedback; commands suppressed");
            return;
        }
        this->GetState(&this->robot_state);
    }

    if (simulation_sync && simulation_running)
    {
        if (!rl_init_done) inference_tick = 0;
        else
        {
            if (inference_tick == 0) RunModel();
            inference_tick = (inference_tick + 1) % params.Get<int>("decimation");
        }
    }

    this->StateController(&this->robot_state, &this->robot_command);

    if (simulation_sync && (control.navigation_mode || (use_cmd_vel && CmdVelFresh())))
        control.x = control.y = control.yaw = 0.0f;

    if (this->control.current_keyboard == Input::Keyboard::R || this->control.current_gamepad == Input::Gamepad::RB_Y)
    {
    if (use_sim_services && sim_reset_world_client->service_is_ready())
        sim_reset_world_client->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
        this->control.current_keyboard = this->control.last_keyboard;
    }
    if (this->control.current_keyboard == Input::Keyboard::Enter || this->control.current_gamepad == Input::Gamepad::RB_X)
    {
        if (simulation_running)
        {
            if (use_sim_services && sim_pause_physics_client->service_is_ready())
                sim_pause_physics_client->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
            std::cout << std::endl << LOGGER::INFO << "Simulation Stop" << std::endl;
        }
        else
        {
            if (use_sim_services && sim_unpause_physics_client->service_is_ready())
                sim_unpause_physics_client->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
            std::cout << std::endl << LOGGER::INFO << "Simulation Start" << std::endl;
        }
        simulation_running = !simulation_running;
        this->control.current_keyboard = this->control.last_keyboard;
    }

    this->control.ClearInput();

    if (simulation_running)
    {
        std::lock_guard<std::mutex> lock(feedback_mutex);
        if (simulation_sync || FeedbackReady()) this->SetCommand(&this->robot_command);
    }
}

bool RL_Sim::SensorStampFresh(const builtin_interfaces::msg::Time &stamp) const
{
    if (stamp.sec == 0 && stamp.nanosec == 0) return true;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) return false;
    const auto now = ros2_node->now();
    const double age = (now - rclcpp::Time(stamp, now.get_clock_type())).seconds();
    return age >= 0.0 && age <= feedback_timeout;
}

bool RL_Sim::TakeFeedbackPair()
{
    if (!simulation_sync || !use_joint_states || !joint_pending || !imu_pending ||
        !FeedbackReady() || robot_command_publisher->get_subscription_count() == 0) return false;
    joint_pending = imu_pending = false;
    return simulation_running;
}

void RL_Sim::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    std::unique_lock<std::mutex> lock(feedback_mutex);
    const auto &orientation = msg->orientation;
    const auto &angular = msg->angular_velocity;
    const double norm = std::hypot(std::hypot(orientation.w, orientation.x), std::hypot(orientation.y, orientation.z));
    if ((use_joint_states && simulation_sync && !SensorStampFresh(msg->header.stamp)) ||
        !std::isfinite(norm) || norm < 1e-6 || !std::isfinite(angular.x) ||
        !std::isfinite(angular.y) || !std::isfinite(angular.z) ||
        msg->orientation_covariance[0] == -1 || msg->angular_velocity_covariance[0] == -1)
    {
        imu_received = imu_pending = false;
        RCLCPP_WARN_THROTTLE(ros2_node->get_logger(), *ros2_node->get_clock(), 2000,
            "Discarding invalid or stale IMU feedback");
        return;
    }
    this->imu = *msg;
    imu.orientation.w /= norm;
    imu.orientation.x /= norm;
    imu.orientation.y /= norm;
    imu.orientation.z /= norm;
    imu_received = true;
    imu_received_at = std::chrono::steady_clock::now();
    if (!simulation_sync || !use_joint_states) return;
    imu_pending = true;
    if (!TakeFeedbackPair()) return;
    lock.unlock();
    RobotControl();
}

bool RL_Sim::CmdVelFresh() const
{
    return cmd_received_at != std::chrono::steady_clock::time_point{} &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - cmd_received_at).count() <= cmd_vel_timeout;
}

void RL_Sim::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) || !std::isfinite(msg->angular.z)) return;
    cmd_received_at = std::chrono::steady_clock::now();
    this->cmd_vel = *msg;
    if (simulation_sync && (use_cmd_vel || control.navigation_mode))
        control.x = control.y = control.yaw = 0.0f;
}

void RL_Sim::joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    if (msg->buttons.size() < 11 || msg->axes.size() < 8) return;
    this->joy_msg = *msg;

    // joystick control
    // Description of buttons and axes(F710):
    // |__ buttons[]: A=0, B=1, X=2, Y=3, LB=4, RB=5, back=6, start=7, power=8, stickL=9, stickR=10
    // |__ axes[]: Lx=0, Ly=1, Rx=3, Ry=4, LT=2, RT=5, DPadX=6, DPadY=7

    if (this->joy_msg.buttons[0]) this->control.SetGamepad(Input::Gamepad::A);
    if (this->joy_msg.buttons[1]) this->control.SetGamepad(Input::Gamepad::B);
    if (this->joy_msg.buttons[2]) this->control.SetGamepad(Input::Gamepad::X);
    if (this->joy_msg.buttons[3]) this->control.SetGamepad(Input::Gamepad::Y);
    if (this->joy_msg.buttons[4]) this->control.SetGamepad(Input::Gamepad::LB);
    if (this->joy_msg.buttons[5]) this->control.SetGamepad(Input::Gamepad::RB);
    if (this->joy_msg.buttons[9]) this->control.SetGamepad(Input::Gamepad::LStick);
    if (this->joy_msg.buttons[10]) this->control.SetGamepad(Input::Gamepad::RStick);
    if (this->joy_msg.axes[7] > 0) this->control.SetGamepad(Input::Gamepad::DPadUp);
    if (this->joy_msg.axes[7] < 0) this->control.SetGamepad(Input::Gamepad::DPadDown);
    if (this->joy_msg.axes[6] < 0) this->control.SetGamepad(Input::Gamepad::DPadLeft);
    if (this->joy_msg.axes[6] > 0) this->control.SetGamepad(Input::Gamepad::DPadRight);
    if (this->joy_msg.buttons[4] && this->joy_msg.buttons[0]) this->control.SetGamepad(Input::Gamepad::LB_A);
    if (this->joy_msg.buttons[4] && this->joy_msg.buttons[1]) this->control.SetGamepad(Input::Gamepad::LB_B);
    if (this->joy_msg.buttons[4] && this->joy_msg.buttons[2]) this->control.SetGamepad(Input::Gamepad::LB_X);
    if (this->joy_msg.buttons[4] && this->joy_msg.buttons[3]) this->control.SetGamepad(Input::Gamepad::LB_Y);
    if (this->joy_msg.buttons[4] && this->joy_msg.buttons[9]) this->control.SetGamepad(Input::Gamepad::LB_LStick);
    if (this->joy_msg.buttons[4] && this->joy_msg.buttons[10]) this->control.SetGamepad(Input::Gamepad::LB_RStick);
    if (this->joy_msg.buttons[4] && this->joy_msg.axes[7] > 0) this->control.SetGamepad(Input::Gamepad::LB_DPadUp);
    if (this->joy_msg.buttons[4] && this->joy_msg.axes[7] < 0) this->control.SetGamepad(Input::Gamepad::LB_DPadDown);
    if (this->joy_msg.buttons[4] && this->joy_msg.axes[6] < 0) this->control.SetGamepad(Input::Gamepad::LB_DPadRight);
    if (this->joy_msg.buttons[4] && this->joy_msg.axes[6] > 0) this->control.SetGamepad(Input::Gamepad::LB_DPadLeft);
    if (this->joy_msg.buttons[5] && this->joy_msg.buttons[0]) this->control.SetGamepad(Input::Gamepad::RB_A);
    if (this->joy_msg.buttons[5] && this->joy_msg.buttons[1]) this->control.SetGamepad(Input::Gamepad::RB_B);
    if (this->joy_msg.buttons[5] && this->joy_msg.buttons[2]) this->control.SetGamepad(Input::Gamepad::RB_X);
    if (this->joy_msg.buttons[5] && this->joy_msg.buttons[3]) this->control.SetGamepad(Input::Gamepad::RB_Y);
    if (this->joy_msg.buttons[5] && this->joy_msg.buttons[9]) this->control.SetGamepad(Input::Gamepad::RB_LStick);
    if (this->joy_msg.buttons[5] && this->joy_msg.buttons[10]) this->control.SetGamepad(Input::Gamepad::RB_RStick);
    if (this->joy_msg.buttons[5] && this->joy_msg.axes[7] > 0) this->control.SetGamepad(Input::Gamepad::RB_DPadUp);
    if (this->joy_msg.buttons[5] && this->joy_msg.axes[7] < 0) this->control.SetGamepad(Input::Gamepad::RB_DPadDown);
    if (this->joy_msg.buttons[5] && this->joy_msg.axes[6] < 0) this->control.SetGamepad(Input::Gamepad::RB_DPadRight);
    if (this->joy_msg.buttons[5] && this->joy_msg.axes[6] > 0) this->control.SetGamepad(Input::Gamepad::RB_DPadLeft);
    if (this->joy_msg.buttons[4] && this->joy_msg.buttons[5]) this->control.SetGamepad(Input::Gamepad::LB_RB);

    this->control.x = this->joy_msg.axes[1]; // LY
    this->control.y = this->joy_msg.axes[0]; // LX
    this->control.yaw = this->joy_msg.axes[3]; // RX
}

void RL_Sim::jointStateCallback(sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
    std::unique_lock<std::mutex> lock(feedback_mutex);
    if ((simulation_sync && !SensorStampFresh(msg->header.stamp)) ||
        !joint_adapter->Update(*msg, robot_state_subscriber_msg))
    {
        state_received = joint_pending = false;
        RCLCPP_WARN_THROTTLE(ros2_node->get_logger(), *ros2_node->get_clock(), 2000,
            "Discarding invalid or stale JointState feedback");
        return;
    }
    state_received_at = std::chrono::steady_clock::now();
    state_received = true;
    joint_pending = true;
    if (!TakeFeedbackPair()) return;
    lock.unlock();
    RobotControl();
}

void RL_Sim::robotStateCallback(const yw_robot_msgs::msg::RobotState::SharedPtr msg)
{
    std::unique_lock<std::mutex> lock(feedback_mutex);
    if (msg->motor_state.size() != robot_state_subscriber_msg.motor_state.size() ||
        !std::all_of(msg->motor_state.begin(), msg->motor_state.end(), [](const auto &motor) {
            return std::isfinite(motor.q) && std::isfinite(motor.dq) && std::isfinite(motor.tau_est);
        }))
    {
        state_received = false;
        return;
    }
    this->robot_state_subscriber_msg = *msg;
    state_received = true;
    state_received_at = std::chrono::steady_clock::now();
    lock.unlock();
    if (simulation_sync)
    {
        auto sample = std::make_shared<sensor_msgs::msg::Imu>();
        sample->orientation.w = msg->imu.quaternion[0];
        sample->orientation.x = msg->imu.quaternion[1];
        sample->orientation.y = msg->imu.quaternion[2];
        sample->orientation.z = msg->imu.quaternion[3];
        sample->angular_velocity.x = msg->imu.gyroscope[0];
        sample->angular_velocity.y = msg->imu.gyroscope[1];
        sample->angular_velocity.z = msg->imu.gyroscope[2];
        imuCallback(sample);
        if (FeedbackReady())
        {
            if (robot_command_publisher->get_subscription_count() == 0)
            {
                RCLCPP_INFO(ros2_node->get_logger(), "Waiting for Genesis command subscription");
                while (rclcpp::ok() && robot_command_publisher->get_subscription_count() == 0)
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                if (!rclcpp::ok()) return;
            }
            RobotControl();
        }
    }
}

void RL_Sim::RunModel()
{
    if (this->rl_init_done && simulation_running)
    {
        this->episode_length_buf += 1;
        this->obs.ang_vel = this->robot_state.imu.gyroscope;
        this->obs.commands[0] = this->control.x;
        this->obs.commands[1] = this->control.y;
        this->obs.commands[2] = this->control.yaw;
        //// Old
        // if (this->control.navigation_mode || this->use_cmd_vel)
        const bool fresh = !simulation_sync || CmdVelFresh();
        if (fresh && (control.navigation_mode || use_cmd_vel))
        {
            this->obs.commands[0] = (float)this->cmd_vel.linear.x;
            this->obs.commands[1] = (float)this->cmd_vel.linear.y;
            this->obs.commands[2] = (float)this->cmd_vel.angular.z;
        }
        else if (control.navigation_mode)
        {
            this->obs.commands[0] = this->obs.commands[1] = this->obs.commands[2] = 0.0f;
        }
        this->obs.base_quat = this->robot_state.imu.quaternion;
        this->obs.dof_pos = this->robot_state.motor_state.q;
        this->obs.dof_vel = this->robot_state.motor_state.dq;

        this->obs.actions = this->Forward();
        if (this->obs.actions.size() != static_cast<size_t>(this->params.Get<int>("num_of_dofs")) ||
            !std::all_of(this->obs.actions.begin(), this->obs.actions.end(), [](float action) { return std::isfinite(action); }))
            throw std::runtime_error("Policy must return one finite action per joint");
        this->ComputeOutput(this->obs.actions, this->output_dof_pos, this->output_dof_vel, this->output_dof_tau);

        if (!this->output_dof_pos.empty())
        {
            output_dof_pos_queue.push(this->output_dof_pos);
        }
        if (!this->output_dof_vel.empty())
        {
            output_dof_vel_queue.push(this->output_dof_vel);
        }
        // tau is actually not computed as output via this policy
        if (!this->output_dof_tau.empty())
        {
            output_dof_tau_queue.push(this->output_dof_tau);
        }

        // this->TorqueProtect(this->output_dof_tau);
        // this->AttitudeProtect(this->robot_state.imu.quaternion, 75.0f, 75.0f);

#ifdef CSV_LOGGER
        std::vector<float> tau_est(this->params.Get<int>("num_of_dofs"), 0.0f);
        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            tau_est[i] = this->joint_efforts[this->params.Get<std::vector<std::string>>("joint_controller_names")[i]];
        }
        this->CSVLogger(this->output_dof_tau, tau_est, this->obs.dof_pos, this->output_dof_pos, this->obs.dof_vel);
#endif
    }
}

std::vector<float> RL_Sim::Forward()
{
    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);

    // If model is being reinitialized, return previous actions to avoid blocking
    if (!lock.owns_lock())
    {
        std::cout << LOGGER::WARNING << "Model is being reinitialized, using previous actions" << std::endl;
        return this->obs.actions;
    }

    std::vector<float> clamped_obs = this->ComputeObservation();

    std::vector<float> actions;
    if (this->params.Get<std::vector<int>>("observations_history").size() != 0)
    {
        this->history_obs_buf.insert(clamped_obs);
        this->history_obs = this->history_obs_buf.get_obs_vec(this->params.Get<std::vector<int>>("observations_history"));
        actions = this->model->forward({this->history_obs});
    }
    // observation history is zero
    else
    {
        actions = this->model->forward({clamped_obs});
    }

    if (!this->params.Get<std::vector<float>>("clip_actions_upper").empty() && !this->params.Get<std::vector<float>>("clip_actions_lower").empty())
    {
        return clamp(actions, this->params.Get<std::vector<float>>("clip_actions_lower"), this->params.Get<std::vector<float>>("clip_actions_upper"));
    }
    else
    {
        return actions;
    }
}

// void RL_Sim::Plot()
// {
//     this->plot_t.erase(this->plot_t.begin());
//     this->plot_t.push_back(this->motiontime);
//     plt::cla();
//     plt::clf();
//     for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
//     {
//         this->plot_real_joint_pos[i].erase(this->plot_real_joint_pos[i].begin());
//         this->plot_target_joint_pos[i].erase(this->plot_target_joint_pos[i].begin());
//         this->plot_real_joint_pos[i].push_back(this->robot_state_subscriber_msg.motor_state[i].q);
//         this->plot_target_joint_pos[i].push_back(this->robot_command_publisher_msg.motor_command[i].q);

//         plt::subplot(this->params.Get<int>("num_of_dofs"), 1, i + 1);
//         plt::named_plot("_real_joint_pos", this->plot_t, this->plot_real_joint_pos[i], "r");
//         plt::named_plot("_target_joint_pos", this->plot_t, this->plot_target_joint_pos[i], "b");
//         plt::xlim(this->plot_t.front(), this->plot_t.back());
//     }
//     // plt::legend();
//     plt::pause(0.01);
// }

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        auto rl_sar = std::make_shared<RL_Sim>(argc, argv);
        rclcpp::spin(rl_sar->ros2_node);
    }
    catch (const std::exception &error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("rl_sim"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
