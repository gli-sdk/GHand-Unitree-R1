# Isaac Lab simulation

[Home](../README.md) · [Troubleshooting](troubleshooting.md)

## 1. Open the scene

Use Ubuntu 22.04 with an NVIDIA GPU. Create the simulation environment, then follow the [Isaac Lab installation guide](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html) for the project versions, Isaac Sim 5.1.0 and Isaac Lab 2.3.2.

```bash
conda create -n isaaclab_stable python=3.11 -y
conda activate isaaclab_stable
```

After installation, run the following in the same environment.

```bash
cd ~/ghand_r1
python -m pip install -r ~/ghand_r1/requirements/simulation.txt
python -c "from isaaclab.app import AppLauncher"
mkdir -p tmp
python scripts/GHand-R1-sim/run_r1ghand.py --mode gui
```

Look for the R1 upper body with both hands and check that `tmp/r1ghand_state.json` updates. Keep this terminal running for teleoperation. The scene uses the bundled [USD](../usd/v2/R1Ghand.usda). No headset or hardware SDK is needed for this step.

## 2. Prepare controller tracking

In a fresh terminal outside Conda, use Ubuntu’s Python 3.10 and ROS 2 Humble. Install the robotics Pinocchio bindings for this interpreter. Generate the model cache once before starting the simulation controller.

```bash
cd ~/ghand_r1
source /opt/ros/humble/setup.bash
sudo apt install python3-tk python3-pip ros-humble-pinocchio
python3 -m pip install --user -r requirements/teleop.txt
python3 -c "import tkinter, casadi, pinocchio as pin; print(pin.RobotWrapper)"
python3 scripts/GHand-R1-sim/r1_a5_ik.py
test -s scripts/GHand-R1-sim/r1_a5_ik_cache.pkl && echo "IK cache ready"
```

## 3. Connect PICO 4

Follow the [PICO setup](configuration.md) and start the bridge in this terminal. In a third terminal outside Conda, open the controller.

```bash
source /opt/ros/humble/setup.bash
cd ~/ghand_r1
python3 scripts/GHand-R1-sim/pico_sim_teleop.py
```

Wait for live PICO input. Select **启用遥操** (Enable), squeeze a controller grip and move it slightly. Check the corresponding arm in simulation. **停止遥操 (回原点)** stops tracking and returns to the home pose.

## Recordings and model conversion

The controller supports recording and playback. [convert_recording_to_sim.py](../scripts/GHand-R1-sim/convert_recording_to_sim.py) converts older single-JSON recordings with `joint_names`, `frames` and `period`. Check the format before using it with a real-robot recording.

To rebuild assets, use [build_r1ghand_urdf.py](../scripts/GHand-R1-sim/build_r1ghand_urdf.py), then [convert_to_usd.py](../scripts/GHand-R1-sim/convert_to_usd.py) in the Isaac environment. Use [diagnose_usd.py](../scripts/GHand-R1-sim/diagnose_usd.py) to inspect the scene and [build_r1ghand_mjcf.py](../scripts/GHand-R1-sim/build_r1ghand_mjcf.py) for MJCF.
