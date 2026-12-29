# Go2W policy control with ROS 2 and Alternate Simulation

## Scope and verification

The default `rl_sim` is a simulator-independent ROS 2 node. It does not launch
Simulation, ros2_control, a robot SDK, or an Isaac simulator. The retained
robot FSMs are Go2W, Go2, B2W and B2. Go2W is the default.

| Configuration | Verification in this migration |
| --- | --- |
| Ubuntu 24.04, ROS 2 Jazzy, Torch 2.11.0+cu128 | All three ROS packages built; real Go2W TorchScript inference over ROS topics passed |
| Ubuntu 22.04, ROS 2 Humble | Shared APIs and build configuration implemented; CI matrix added, not run locally |
| MuJoCo 3.10.0 | Optional executable compiled with matching upstream 3.10 viewer sources; no graphical or physics run |
| ONNX Runtime 1.23.2 | Opt-in native backend and downloader configured; ONNX model inference not tested |
| ros2_control plugins | Jazzy compile checked; controller lifecycle/hardware operation not tested |
| Simulation | No Simulation code changed; synthetic feedback used for the integration test, not a locomotion test |

Gazebo Classic launch files and examples are legacy assets, not a Jazzy/Harmonic
migration. Do not use them for this workflow. Hardware deployment is opt-in and
has not been tested. This migration does not restore robot implementations
already removed from this fork, or certify all retained policies.

## NOTE: Using robot_msgs instead of yw_robot_msgs
CTRL+SHIFT+F all "yw_robot_msgs" in this repository and replace with "robot_msgs". 

## Build in the enclosing workspace

Use one distro per shell, and build separate workspaces on the two Ubuntu
versions. Do not reuse generated build/install directories across distros.

On the current Jazzy machine:

```bash
source /opt/ros/jazzy/setup.bash
cd /root/yw_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-up-to rl_sar \
  --executor sequential --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DLIBTORCH_DIR=/usr/local/lib/python3.12/dist-packages/torch \
  -DUSE_MUJOCO=OFF -DBUILD_REAL_ROBOTS=OFF
source install/setup.bash
ros2 run rl_sar rl_sim Simulation_sync:=false
```

On Humble, source `/opt/ros/humble/setup.bash` and point `LIBTORCH_DIR` at that
machine's Torch package or native LibTorch distribution. It must contain
`include`, `lib`, and `share/cmake/Torch`. The Python 3.12 path above is specific
to the tested Jazzy machine, not a Humble requirement.

The helper performs the same core build without downloads or manifest symlinks:

```bash
LIBTORCH_DIR=/usr/local/lib/python3.12/dist-packages/torch \
  bash /root/yw_ws/src/rl_sar/build.sh
```

To also build the optional controller plugins, append `rl_sar
robot_joint_controller` to that helper command. The helper infers the workspace
two directories above this repository; `RL_SAR_WORKSPACE` overrides it.

Policy assets are installed under `share/rl_sar/policy`. To use edited source
assets without reinstalling, run with
`--ros-args -p policy_dir:=/root/yw_ws/src/rl_sar/policy`.

## Start policy mode

1. Start the Simulation bridge and continuously publish joint feedback and IMU.
2. Run `ros2 run rl_sar rl_sim`. The node starts in passive damping mode, not policy mode.
3. Request standing if needed, then wait at least 3 seconds for the Go2W get-up interpolation and verify the posture in Simulation.
4. Request policy mode only when the simulated robot is ready.

```bash
ros2 service call /rl_sim_node/stand_up std_srvs/srv/Trigger '{}'
ros2 service call /rl_sim_node/start_policy std_srvs/srv/Trigger '{}'
```

These are separate commands: do not immediately run both while the robot is
still standing up. `start_policy` deliberately permits a direct transition for
an already-standing external robot; it does not check balance or contact.
Service success acknowledges a queued transition, not successful model loading.
Check the node's model-loading log and command gains. Services reject requests
without fresh feedback or while control is paused.

```bash
ros2 topic pub --rate 20 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.3, y: 0.0}, angular: {z: 0.0}}'
ros2 service call /rl_sim_node/passive std_srvs/srv/Trigger '{}'
```

Keyboard equivalents in an interactive terminal are `0` (stand), `1` (policy),
and `P` (passive). Keyboard input is automatically disabled without a TTY.
Use `-p keyboard:=false` for explicit headless operation. Enter toggles controller
publication/inference, not Simulation physics. Simulation reset/pause belongs to the
Simulation application; no reset is sent on startup.

## ROS topic contract

These are root-namespace names. All topic names are relative in the node, so
`--ros-args -r __ns:=/go2w` puts them under `/go2w`. Ordinary ROS remapping works.
Service names then become `/go2w/rl_sim_node/start_policy`, etc.

| Direction relative to Simulation | Topic | Type | QoS / nominal rate |
| --- | --- | --- | --- |
| Subscribe, apply actuation | `/robot_joint_controller/command` | `robot_msgs/msg/RobotCommand` | Reliable, volatile, keep-last 1; 200 Hz |
| Publish joint feedback | `/robot_joint_controller/state` | `robot_msgs/msg/RobotState` | Best-effort or reliable, volatile; preferably 200 Hz |
| Publish base IMU | `/imu` | `sensor_msgs/msg/Imu` | Best-effort or reliable, volatile; preferably 200 Hz |
| Publish desired base motion | `/cmd_vel` | `geometry_msgs/msg/Twist` | Reliable, volatile, keep-last 1; typically 20-50 Hz |
| Optional gamepad | `/joy` | `sensor_msgs/msg/Joy` | Best-effort or reliable; F710 layout, at least 11 buttons and 8 axes |

The custom messages must come from this repository's `robot_msgs` package, not
`yw_robot_msgs`. Source the workspace overlay in the bridge process, too. A
Python bridge needs a ROS-compatible interpreter that can import `rclpy` and
`robot_msgs.msg`; a separate Simulation environment may need a separate ROS bridge
process if its Python ABI does not match the distro.

Both processes must have compatible DDS discovery/network settings and the same
`ROS_DOMAIN_ID`. Use the same ROS distro on both sides for the supported setup.
Do not run a second controller publishing this command topic.

### Fixed joint order

Both message arrays must contain exactly **16** elements. There is no joint-name
field. Map Simulation DOF indices by name, not by its internal ordering. The current
Go2W base and policy `joint_mapping` are identity:

| Index | Joint |
| --- | --- |
| 0 | FR_hip_joint |
| 1 | FR_thigh_joint |
| 2 | FR_calf_joint |
| 3 | FL_hip_joint |
| 4 | FL_thigh_joint |
| 5 | FL_calf_joint |
| 6 | RR_hip_joint |
| 7 | RR_thigh_joint |
| 8 | RR_calf_joint |
| 9 | RL_hip_joint |
| 10 | RL_thigh_joint |
| 11 | RL_calf_joint |
| 12 | FR_foot_joint (wheel) |
| 13 | FL_foot_joint (wheel) |
| 14 | RR_foot_joint (wheel) |
| 15 | RL_foot_joint (wheel) |

If your model uses different wheel names, map them explicitly to these slots.
Match joint-axis signs and zero offsets to the trained Go2W model. A correctly
ordered array is not sufficient if the Simulation model uses different conventions.

### Output: hybrid commands, not raw network actions

`RobotCommand.motor_command` is an array of `MotorCommand`, with float32 fields:

```text
q    desired joint angle, rad
dq   desired joint angular velocity, rad/s
tau  feed-forward torque, N*m
kp   position gain, N*m/rad
kd   velocity gain, N*m/(rad/s)
```

For every physics step, apply the most recent command using measured current
joint position and velocity:

$$
\tau_{applied,i}=\mathrm{clip}\left(
k_{p,i}(q_{cmd,i}-q_i)+k_{d,i}(\dot q_{cmd,i}-\dot q_i)+\tau_{ff,i},
-\tau_{limit,i},\tau_{limit,i}\right).
$$

Use Simulation force/torque actuation for this computed torque, OR configure its
native position/velocity controllers to implement exactly this law. Do not apply
both, and do not teleport joints to `q` every step. Recompute the PD terms at the
physics rate, not just when a ROS callback arrives. Keep callback/physics access
to the latest command synchronized.

In policy mode, leg gains are `kp=20`, `kd=0.5`; wheels use `kp=0`, `kd=0.5` and
are velocity controlled. `tau` is currently **zero**: it is feed-forward torque,
not the total torque. Applying only `tau` would produce no actuation. Get-up and
passive modes use different gains; honor each received command's gains.

The current policy's torque limits are 23.5 N*m for all 16 joints. Enforce these
and any stricter model/actuator limits on the Simulation side. Policy scaling and
default-position offsets are already applied in `rl_sim`; do not apply them
again. Hip action scale is 0.125, thigh/calf scale 0.25, wheel velocity scale 5.

### Input: joint feedback

Publish `RobotState.motor_state`, exactly 16 `MotorState` entries in the order
above. Set `q` to actual angle in rad, `dq` to actual velocity in rad/s, and
`tau_est` to actual applied/estimated torque in N*m. If torque feedback is
unavailable, zero is accepted; this policy does not observe torque.
`ddq` and `cur` may be zero and are not used by this policy.

Synchronized `rl_sim` uses `RobotState.imu` when simulation has `robot_state_pub` enabled.
Comment out `robot_state_pub` in simulation config file to use separate sensor topics.
`use_joint_states` defaults to `false`. To replace `robot_joint_controller/state`
with `sim/joint_states` (`sensor_msgs/msg/JointState`) and a separate `sim/imu` (`sensor_msgs/msg/Imu`) in synchronized robot simulation, run:

```bash
ros2 run rl_sar rl_sim --ros-args -p use_joint_states:=true -p simulation_sync:=true -p inference_device:=gpu
```

Start the controller before a step-driven simulator and ensure discovery before
the first IMU publication. Both subscriptions use volatile, best-effort QoS with
depth one. A missed IMU can stall a simulator waiting for the next command.
Each synchronized tick consumes one fresh, valid sample from each topic in either
arrival order. Neither sample can be reused on the next tick. Omit `simulation_sync:=true`
for a continuously publishing simulator using the controller's periodic loop.

Include each configured `joint_names` entry exactly once, in any order, with
finite `position`, `velocity` and `effort` arrays of matching length. These indexes matches those as defined in *sim_config.yaml* for the corresponding robot. These feed
`q`, `dq` and `tau_est` respectively. Use the controller's clock domain for
nonzero stamps; future stamps and samples older than `feedback_timeout` are
rejected. Zero stamps use receipt time only. Both streams must remain fresh.

### Input: IMU and base motion

`Imu.orientation` must represent the base/body orientation **in the world**
(body-to-world rotation), with a Z-up world and body axes X forward, Y left,
Z up. ROS stores quaternion components in named `x,y,z,w` fields; internal policy
storage is `w,x,y,z`. Explicitly reorder Simulation output if necessary. Identity
is `x=y=z=0, w=1`. A level base must produce projected gravity `(0,0,-1)`.

`Imu.angular_velocity` must be in the **body frame**, in rad/s. If Simulation gives
world angular velocity, transform it with the transpose/inverse of the
body-to-world rotation. No TF lookup or automatic frame conversion is done.
`header.frame_id` should identify the base, but is not used for transformation.
Linear acceleration is currently unused. Do not mark orientation or angular
velocity unavailable with covariance `[0] = -1`. Zero/invalid quaternions and
nonfinite required values are rejected; valid quaternions are normalized.

`Twist.linear.x`, `linear.y`, and `angular.z` are desired body-frame forward,
lateral and yaw speeds (m/s, m/s, rad/s). They are commands, not measured base
velocities. This Go2W policy does not require a base-linear-velocity/odometry topic.
`use_cmd_vel=true` by default. With `Simulation_sync:=true`, manual velocity works until a fresh `/cmd_vel` message arrives. A fresh stream (including zeros) takes priority and clears manual targets. After `cmd_vel_timeout` wall seconds without messages the target returns to zero and manual input is accepted again. Set `use_cmd_vel=false` for manual control. Navigation mode (`N`) explicitly selects ROS input regardless of this setting.

## Timing and failure handling

- Base control period is 0.005 s (200 Hz), decimation 4 gives inference at 50 Hz.
- ROS callbacks, FSM updates and inference run in a single executor; inference is CPU TorchScript even when linked to a CUDA-enabled Torch installation.
- Timing is wall-clock based, not a `/clock`-driven lockstep interface. Run Simulation near real time; validate stability if changing simulation speed or the trained control interval.
- Both joint feedback and IMU must arrive within `feedback_timeout` (default 0.1 s). Invalid or missing feedback suppresses commands and requests passive mode. Recovery does not automatically rearm the policy.
- Simulation must implement its own command-age watchdog, for example 0.1 s, and zero torque or enter a deliberately configured damping state on timeout. Never hold the last policy command indefinitely.
- `/cmd_vel` expires after `cmd_vel_timeout` (default 0.5 s) and then requests zero motion. This does not stop the balancing policy; use passive mode or stop the simulation when appropriate.
- Freshness checks use local steady-clock receipt times. `RobotState` has no timestamp and IMU timestamps are not used for synchronization. Publish both streams from the same simulation step; this interface does not detect replayed but continually arriving data.
- Parameters are read at startup. To change them, restart with e.g. `--ros-args -p feedback_timeout:=0.2 -p keyboard:=false`.

`start_joint_controller=false` and `use_gazebo_services=false` are the external
simulator defaults. Leave both false for Simulation. Turning them on requires an
independently configured legacy controller manager/Gazebo setup.

## Dependencies and installation record

The core Jazzy build used the existing Torch 2.11.0+cu128 installation and CUDA
12.8 toolkit, plus existing TBB, yaml-cpp, Python development and ROS packages.
No Torch, torchvision, torchcodec, torchmetrics, torch-hungarian, ONNX, MuJoCo,
IsaacGym or IsaacSim Python package was installed or changed. The extra Torch
packages are not dependencies of the C++ inference executable.

For a fresh ROS machine, the core native prerequisites are:

```bash
sudo apt-get install build-essential cmake python3-colcon-common-extensions \
  python3-dev libtbb-dev libyaml-cpp-dev \
  ros-${ROS_DISTRO}-rclcpp ros-${ROS_DISTRO}-ament-index-cpp \
  ros-${ROS_DISTRO}-sensor-msgs ros-${ROS_DISTRO}-geometry-msgs \
  ros-${ROS_DISTRO}-std-srvs ros-${ROS_DISTRO}-rosidl-default-generators
```

A CUDA Torch distribution may require its matching CUDA development toolkit at
CMake configure time even when inference runs on CPU. A standalone **CPU
LibTorch 2.11.0** distribution is an alternative, without replacing Python Torch.
The opt-in download helper stores it inside this repository, not system Python:

```bash
cd /root/yw_ws/src/rl_sar
bash scripts/download_inference_runtime.sh libtorch
```

The default Go2W model is TorchScript `.pt`; it cannot be loaded with
`USE_TORCH=OFF`. ONNX is optional. To use it, obtain the native ONNX Runtime 1.23.2
C++ distribution and set `-DUSE_ONNX=ON -DONNX_RUNTIME_DIR=/path/to/onnxruntime`.
The pip package alone is not a complete C++ SDK. A compatible exported `.onnx`
model and an updated policy `model_name` are required; no policy conversion was
performed here. The download helper's `onnx` option selects native 1.23.2.

Additional packages actually installed for optional-backend compilation:

```bash
apt-get install -y --no-install-recommends --no-upgrade \
  ros-jazzy-controller-interface ros-jazzy-realtime-tools \
  ros-jazzy-control-toolbox ros-jazzy-urdf
apt-get install -y --no-install-recommends --no-upgrade libglfw3-dev
apt-get install -y --no-install-recommends --no-upgrade liblodepng-dev
```

The first command added 20 packages; `ros-jazzy-urdf` was already installed.
Dependencies included `libcap-dev`, `libexpected-dev`, `python3-jinja2`,
`python3-markupsafe`, `python3-typeguard`, and Jazzy `backward-ros`, `control-msgs`,
`generate-parameter-library`, `generate-parameter-library-py`,
`hardware-interface`, `joint-limits`, `pal-statistics`, `pal-statistics-msgs`,
`parameter-traits`, `rsl`, `tcb-span`, and `tl-expected`. GLFW added `libglfw3-dev`
and `libglfw3`; LodePNG added `liblodepng-dev` and `liblodepng0`. Total: **24 new
APT packages, none upgraded or removed**. These optional dependencies are not
needed for the Simulation-only controller.

## Optional MuJoCo 3.10 build

The old bundled viewer targets MuJoCo 3.2-era APIs. For 3.10, use matching upstream
viewer sources, not just a renamed shared library. Validation initialized only
the existing joystick submodule and downloaded MuJoCo 3.10 source to `/tmp`:

```bash
cd /root/yw_ws/src/rl_sar
git submodule update --init --depth 1 -- src/rl_sar/library/thirdparty/joystick
curl --fail --location https://github.com/google-deepmind/mujoco/archive/refs/tags/3.10.0.tar.gz \
  --output /tmp/rl_sar-mujoco-3.10.0-source.tar.gz
tar -xzf /tmp/rl_sar-mujoco-3.10.0-source.tar.gz -C /tmp mujoco-3.10.0/simulate
cmake -S src/rl_sar -B /tmp/rl_sar-mujoco310 \
  -DUSE_CMAKE=ON -DUSE_MUJOCO=ON \
  -DLIBTORCH_DIR=/usr/local/lib/python3.12/dist-packages/torch \
  -DMUJOCO_DIR=/usr/local/lib/python3.12/dist-packages/mujoco \
  -DMUJOCO_SIMULATE_DIR=/tmp/mujoco-3.10.0/simulate
cmake --build /tmp/rl_sar-mujoco310 --parallel 2
```

Choose persistent dependency/build directories for long-term use. The executable
was compiled only; robot description assets, a display, and simulation tuning
are still needed for an actual viewer run. Nothing here starts MuJoCo in Simulation.

## Regression test and troubleshooting

```bash
source /opt/ros/jazzy/setup.bash
source /root/yw_ws/install/setup.bash
ctest --test-dir /root/yw_ws/build/rl_sar --output-on-failure
ros2 topic info /robot_joint_controller/command --verbose
ros2 topic hz /robot_joint_controller/state
ros2 topic hz /imu
ros2 interface show robot_msgs/msg/RobotCommand
```
For *robot_msgs*, remove the file *COLCON_IGNORE* from if will like to test with *robot_msgs* from **rl_sar** repository. 

The C++ integration test starts `rl_sim` under a unique namespace, publishes
synthetic feedback, loads the actual policy, checks hybrid gains, malformed
feedback rejection, independent state/IMU timeouts, and passive recovery. Its
child log is `/root/yw_ws/build/rl_sar/rl_sim_smoke.log`. It does not prove Simulation
locomotion stability, which depends on the model, actuator and contact dynamics.

No command messages means check **both** input topics, their 16-element ordering,
IMU validity, namespace and QoS first. Passive commands with zero `kp` mean the
node is not yet in policy mode. Model-loading errors can indicate a wrong
`policy_dir`, missing native Torch support, or a non-TorchScript checkpoint.
Jazzy plugin deprecation warnings and Torch's missing optional `kineto` warning
were present but did not prevent the tested build/inference.

