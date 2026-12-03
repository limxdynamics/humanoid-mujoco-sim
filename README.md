<p align="center">
  <img src="doc/banner.png" alt="humanoid-mujoco-sim: the HU_D04_01 humanoid waving on a MuJoCo floor, labelled with the 1 ms timestep and the limxsdk address 127.0.0.1" width="100%">
</p>

<p align="center">
  <b>English</b> | <a href="README_cn.md">中文</a>
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-Apache--2.0-2f6feb" alt="License: Apache-2.0"></a>
  <img src="https://img.shields.io/badge/MuJoCo-3.x-2f6feb" alt="MuJoCo 3.x">
  <img src="https://img.shields.io/badge/Python-3.8%2B-2f6feb" alt="Python 3.8+">
  <img src="https://img.shields.io/badge/platform-Linux%20x86__64-2f6feb" alt="Linux x86_64">
  <a href="https://huggingface.co/spaces/limxdynamics/oli-teleop"><img src="https://img.shields.io/badge/Try%20in%20browser-Oli%20Teleop-FF9D00?logo=huggingface&logoColor=white" alt="Try in browser: Oli Teleop"></a>
  <a href="https://github.com/limxdynamics/limxdynamics/blob/main/doc/wechat_qr.png"><img src="https://img.shields.io/badge/WeChat-Developer%20Community-07C160?logo=wechat&logoColor=white" alt="WeChat Community"></a>
</p>
<p align="center"><sub>For partnership and procurement inquiries, contact <a href="mailto:opensource@limxdynamics.com">opensource@limxdynamics.com</a></sub></p>

# humanoid-mujoco-sim

> **Part of the Oli humanoid open-source ecosystem.** Where to start and the other Oli repositories: [Oli quick start](https://github.com/limxdynamics/limxdynamics/blob/main/doc/quickstart.md#oli).

MuJoCo simulation environment for LimX humanoid robots (HU_D03, HU_D04). Use it to visualize robot models, test motion controllers, and validate RL policies in simulation before deploying to hardware.

> **Scope:** the simulator only. It does not contain a controller or policy;
> run one next to it, for example
> [humanoid-rl-deploy-ros2](https://github.com/limxdynamics/humanoid-rl-deploy-ros2).

## Highlights

- **Same interface as the robot.** The simulator talks
  [limxsdk](https://github.com/limxdynamics/limxsdk-lowlevel), so a controller
  written for the robot connects to `127.0.0.1` here and to `10.192.1.2` there.
- **Real ankle and waist linkages.** The bundled `kinematic_projection` maps
  joint commands to the push-rod motors the way the robot does.
- **Virtual joystick included.** `robot-joystick` stands in for the robot's
  remote controller, keyboard-driven.
- **One file to read.** `simulator.py` is about 250 lines: load the model,
  apply PD commands, publish joint state and IMU at the model's 1 kHz step.

## Supported robots

| | Model | Description | Joints | Format |
|:-:|---|---|:-:|---|
| <img src="doc/model_hu_d04_01.png" width="320"> | `HU_D04_01` | Full-size humanoid | 31 | MJCF ([humanoid-description](https://github.com/limxdynamics/humanoid-description)) |
| <img src="doc/model_hu_d03_03.png" width="320"> | `HU_D03_03` | Previous generation, discontinued | 31 | MJCF ([humanoid-description](https://github.com/limxdynamics/humanoid-description)) |

## How it works

<p align="center">
  <img src="doc/how_en.png" alt="Three programs on one computer: robot-joystick sends buttons to your controller; simulator.py publishes RobotState and ImuData every 1 ms step and applies the RobotCmd it receives as torque = Kp (q* - q) + Kd (dq* - dq) + tau" width="100%">
</p>

## Quick start

### Prerequisites

- Python 3.8 or higher
- Linux (x86_64)

> The bundled `prebuild/kinematic_projection` helper is x86_64-only. aarch64 users can install the limxsdk wheel but simulation functionality will be limited.

### Install

```bash
# Clone with submodules (HTTPS)
git clone --recurse-submodules https://github.com/limxdynamics/humanoid-mujoco-sim.git
cd humanoid-mujoco-sim

# Install dependencies
pip install -r requirements.txt

# Install the LimX motion control SDK
pip install limxsdk-lowlevel/python3/amd64/limxsdk-*.whl
```

### Set Robot Type

Available models: `HU_D03_03`, `HU_D04_01`

```bash
echo 'export ROBOT_TYPE=HU_D04_01' >> ~/.bashrc && source ~/.bashrc
```

### Run

```bash
python simulator.py
```

A MuJoCo window opens with the robot. With no controller running yet, the robot is not actuated and slumps to the floor; start a controller (see [Connect a controller](#connect-a-controller)), then click **Reset** in the left panel. Use mouse (right-click + drag) to rotate the view, scroll to zoom.

![The HU_D04_01 standing and waving in the MuJoCo window, driven by a controller](doc/simulator.gif)

## Connect a controller

Start `simulator.py` first, then your controller with robot address
`127.0.0.1`. With
[humanoid-rl-deploy-ros2](https://github.com/limxdynamics/humanoid-rl-deploy-ros2):

```bash
ros2 launch robot_hw humanoid_hw_sim.launch.py
```

In the virtual joystick, hold `Q` (L1) and press `I` (Y) to stand, or `L` (B)
for the greeting motion; click **Reset** in MuJoCo if the robot has fallen.

Writing your own controller with limxsdk (`Robot(RobotType.Humanoid)`):

- Fill `RobotCmd.motor_names` with `robot.getMotorNames()`. Commands without
  names are rejected by `kinematic_projection` ("joint name: is incorrect")
  and the robot stays limp.
- `simulator.py` steps the model at its own timestep (1 ms) in real time; on a
  slow computer the simulation runs slower than real time.

## Controls

**MuJoCo window**

| Key | Action |
|-----|--------|
| `Tab` | Toggle left/right UI panels |
| `Space` | Pause / Resume simulation |
| Right-click + drag | Rotate camera |
| Scroll | Zoom |

**Virtual joystick** (`robot-joystick`, keyboard in place of the remote):

```bash
# Linux
./robot-joystick/robot-joystick
# Windows
robot-joystick/robot-joystick.exe
```

## Related repositories

- [humanoid-description](https://github.com/limxdynamics/humanoid-description) — Robot model files (URDF/MuJoCo)
- [humanoid-rl-deploy-python](https://github.com/limxdynamics/humanoid-rl-deploy-python) — Python RL policy deployment
- [humanoid-rl-deploy-cpp](https://github.com/limxdynamics/humanoid-rl-deploy-cpp) — ROS-free C++ RL deployment
- [humanoid-rl-isaaclab](https://github.com/limxdynamics/humanoid-rl-isaaclab) — RL training with Isaac Lab

## License

Apache License 2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
