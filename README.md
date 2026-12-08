# F1TENTH gym environment ROS2 communication bridge

This is a containerized ROS communication bridge for the F1TENTH gym environment that turns it into a simulation in ROS2. This is a fork of [f1tenth_gym_ros](https://github.com/f1tenth/f1tenth_gym_ros/tree/dev-humble) on the `dev-humble` branch. The original README is found [here](./original.README.md)

## Prerequisites

The recommended setup is to use a Docker for containerization and Foxglove for visualization so those are the only prerequisites for running the simulation:
- [Docker](https://docs.docker.com/desktop/)
- [Foxglove Studio](https://foxglove.dev/download)

You can also run it natively if you want, for that see the [original README](./original.README.md)

## Usage

A github action automatically publishes a ready to use docker image. Here is the minimal docker-compose.yml file to use:
```
services:
  sim:
    image: ghcr.io/vaul-ulaval/f1tenth_gym_ros:latest
    entrypoint: bash -c "source /opt/ros/humble/setup.bash && source /sim_ws/install/local_setup.bash && ros2 launch f1tenth_gym_ros gym_bridge_launch.py"
    ports:
      - 8765:8765 # Foxglove
```

1. Copy the content above in a file called `docker-compose.yml`
2. Launch the simulation
```bash
docker compose pull && docker compose up
```
3. Open Foxglove Studio on `localhost:8765`
4. Install the `Teleop Twist (local)` [Foxglove extension](https://docs.foxglove.dev/docs/extensions)
5. Click on the `Teleop Twist (local)` at the bottom of the panel
6. You should be able to teleoperate the robot using `i` (forward), `j` (left), `k` (backward), `l` (right) and see its map and laser scan

![Foxglove visualization](assets/foxglove.png)

## Autonomous controller

The [disparity extender](https://github.com/vaul-ulaval/disparity_extender) is included as a git submodule (`git submodule update --init` after cloning) and launched with the sim. It subscribes to `/scan` and publishes on `/drive`, and also publishes `/scan_extended` and `/target_direction` for visualization in Foxglove.

Select it in [config/sim.yaml](config/sim.yaml) under `controller`: `type: 'disparity_extender'` to drive autonomously, or `type: 'none'` to teleoperate. `config` picks the parameter file from `disparity_extender/config/` (`sim_disparity_extender.yaml` by default). Parameters can also be changed live with `ros2 param set /disparity_extender <name> <value>`, since the node reloads them every 2 s.

## Comparing the simulation with real runs

[compare.bash](compare.bash) replays the commands of a real rosbag (`/ackermann_cmd`) in the simulator and compares the simulated trajectory with the real one, using [evo](https://github.com/MichaelGrupp/evo) for the metrics. Run it from the repo root (Git Bash); it uses the sim container, or a temporary one if the sim is not running:

```bash
./compare.bash rosbags/Race4_pouliot --map maps/race_2026_12_03_map              # open loop
./compare.bash rosbags/Race4_pouliot --map maps/race_2026_12_03_map --segment 2  # restart every 2 s
./compare.bash rosbags/D0.2_S2.0                                                 # no map
./compare.bash -h                                                                # all options
```

- **Reference trajectory**: with `--map`, the lidar scans are localized on the map ([tools/lidar_localization.py](tools/lidar_localization.py)), so the reference is unaffected by wheel slip. It takes ~1 min for a 90 s bag and is cached in `trajectories/.lidar_cache/`. Without `--map`, the reference is the EKF odometry (wheel speed + IMU), which is wrong whenever the wheels slip.
- **Simulation**: starts from the real state (pose, ground speed and slip angle from the lidar, yaw rate, wheel speed). It is open loop, so errors accumulate; `--segment S` restarts it from the real state every S seconds, so the error measures how well the model predicts S seconds ahead. Model settings come from [config/sim.yaml](config/sim.yaml), or `--dynamic-model`, `--tire-model`, `--vehicle-params`.
- **Results** in `trajectories/<bag>/` (`-o` to change): `summary.txt` (position errors of the sim and of the EKF against the reference), `map.png` (trajectories over the map), `speeds.png` (lidar ground speed vs wheel speed vs sim vs command: the gap between the first two is the wheel slip), evo plots (`ape_*.png`, `traj_*.png`) and the trajectories as TUM files for any other evo command.
