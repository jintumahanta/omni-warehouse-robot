# omni_robot: an omnidirectional warehouse robot (ROS 2 Jazzy + Gazebo Harmonic)

A four-wheel omnidirectional (holonomic) robot built from the kinematics up: a Python
simulation of the drivetrain, a ROS 2 control stack, a simulated warehouse in Gazebo, SLAM
mapping, and autonomous pickup / drop-off missions with Nav2, plus a measured comparison
between omnidirectional and car-like ("locked") motion on the same robot.

## Results

Same robot, same warehouse, same four-stop delivery route (pickup A, drop-off C, pickup B,
drop-off D; about 7.4 m per leg). "locked" is the same robot with sideways motion switched
off, so it has to rotate like a car.

| Mode | Trips | Succeeded | Time (s) | Total turning (deg) | Position error at stop (cm) | Heading error (deg) |
|---|---|---|---|---|---|---|
| omni | 16 | 16/16 | 20.6 | 169 | 0.9 | 7.4 |
| locked | 4 | 4/4 | 18.5 | 367 | 9.3 | 4.1 |

What this shows, and what it does not:

* The omnidirectional robot turned about **54% less** (169 vs 367 degrees per trip).
* It stopped about **10x closer** to the marker (0.9 cm vs 9.3 cm). Nav2 accepts a stop within
  10 cm, and the locked robot ended just inside that limit, while the omni robot could nudge
  sideways to line up exactly.
* It was **not faster**: the locked robot was slightly quicker (18.5 s vs about 21 s on a full leg).
* "Total turning" adds up every small heading correction, so about 170 degrees does not mean the
  robot spun that much. It is not "zero rotation".
* Small sample: 4 locked trips against 16 omni trips, one warehouse, simulation only. The omni
  average also includes a few shorter first trips (about 3.7 m).

Raw data: `docs/results/missions.csv`. Summary tool: `scripts/summarize_results.py`.

## What is in it

1. **Drivetrain simulation (Python)**: inverse and forward kinematics for four 45-degree omni
   wheels, wheel-speed saturation handled by scaling (keeps the direction of travel) instead of
   clipping, a motor model with PID speed control, waypoint following and animation.
   See `simulation/`.
2. **ROS 2 package `omni_robot`**: `kinematics_node` turns `/cmd_vel` into wheel speeds, scales
   them to the motor limit, computes the motion the wheels can actually deliver, publishes
   odometry, joint states and TF, and stops the robot if commands go quiet.
3. **Gazebo warehouse**: 14 x 10 m, 8 shelf units, 1.5 m aisles, four floor markers (two
   pickups, two drop-offs), a 720-beam 2D LiDAR (10 m, 10 Hz) and an IMU (100 Hz).
4. **SLAM**: `slam_toolbox` builds the map; settings tuned for a simulated robot with
   drift-free odometry.
5. **Navigation**: Nav2 with the MPPI controller in `Omni` mode (or `DiffDrive` for the locked
   comparison). Parameter files are generated from the installed Nav2 defaults.
6. **Missions**: `ros2 run omni_robot mission goto A` and `mission deliver`. Every trip logs
   time, distance, turning and arrival error to a CSV.

## Architecture

```mermaid
flowchart LR
    MR["mission runner"] -- "NavigateToPose" --> NAV["Nav2: planner + MPPI controller"]
    NAV -- "/cmd_vel" --> KIN["kinematics_node: inverse kinematics, wheel-limit scaling, forward kinematics"]
    KIN -- "/base_cmd_vel + /wheel_*_cmd" --> BR["ros_gz_bridge"]
    BR <--> GZ["Gazebo Harmonic: warehouse + omni robot"]
    BR -- "/scan, /odom, /tf" --> SLAM["slam_toolbox"]
    SLAM -- "/map, map to odom" --> NAV
    BR -- "/odom, /tf" --> NAV
```

## Run it

Needs ROS 2 Jazzy and Gazebo Harmonic:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-xacro ros-jazzy-rviz2 ros-jazzy-teleop-twist-keyboard
mkdir -p ~/omni_ws/src && cd ~/omni_ws/src
git clone <this repo> omni_robot
cd ~/omni_ws && colcon build --packages-select omni_robot --symlink-install
```

Then, one terminal each (run `source ~/omni_ws/install/setup.bash` first in each), and
wait for each step to settle before starting the next:

```bash
ros2 launch omni_robot gazebo.launch.py                  # 1. Gazebo + RViz
ros2 launch omni_robot slam.launch.py                    # 2. SLAM
ros2 launch omni_robot nav2.launch.py                    # 3. Nav2 (add mode:=locked for the comparison)
ros2 run omni_robot mission deliver --rounds 1 --mode omni   # 4. deliveries
python3 scripts/summarize_results.py                     #    results table
```

Start Gazebo and SLAM before moving the robot: the map frame is anchored at the spawn pose,
which is what makes the marker coordinates line up with the world.

## Design decisions and what went wrong along the way

* **Scale, do not clip, when a wheel saturates.** Clipping wheels one by one changes their
  ratio, so the robot drifts off the commanded direction. Scaling all four by the same factor
  keeps the direction and only slows the robot.
* **Python simulation and Gazebo agree.** Driving the same commands, Gazebo odometry and the
  Python kinematics matched to a few millimetres for forward, rotation and sideways motion.
* **Gazebo base is velocity-driven.** Gazebo has no omni wheel, so the base is moved by a
  velocity-control plugin using the motion the wheels can deliver, and the wheels spin for show.
  This keeps the control stack testable, but see the limitations.
* **Ground-truth odometry changed the SLAM settings.** With no drift to correct, loop closure
  is switched off (eight identical shelves invite false matches) and the scan-matching window is
  narrow. The first map was speckled: too few LiDAR beams (360) and an over-eager scan matcher.
* **Nav2 defaults assume a car.** The velocity smoother ships with sideways speed set to 0, the
  frame name is `base_footprint`, and the timing allowances (0.1 s transforms, 20 ms planner
  acknowledgement) are too tight for a laptop running four heavy programs. All patched, with
  every change listed by the generator script.

## Limitations

* The base is velocity-commanded in Gazebo; there is no roller-level wheel physics, and the
  wheel-level PID lives only in the Python simulation.
* Odometry is perfect in simulation, so this does not test drift or loop closure.
* The map was built by driving by hand. Autonomous exploration is not implemented.
* Small sample for the locked mode; a single warehouse; no moving obstacles.
* Tested on WSL2 with software rendering on a laptop.

## Future work

* Frontier-based autonomous exploration, scored against a ground-truth map drawn from the world file.
* Roller-level omni wheel physics with anisotropic friction.
* Noisy odometry with loop closure; moving obstacles; precise docking at the markers.

## Layout

```
omni_robot/        ROS 2 python package: kinematics, kinematics_node, mission runner
launch/            gazebo, slam, nav2 launch files (display.launch.py: RViz only)
config/            bridge, SLAM and Nav2 parameter files (omni and locked)
urdf/ worlds/      robot model and warehouse world
maps/              saved map from the hand-driven run
scripts/           summarize_results.py, generate_nav2_params.py (if present)
simulation/        the standalone Python drivetrain simulation
docs/              interview notes, demo script, results
```

## License

MIT, see `LICENSE`.
