# F1TenthSim

## Project goal

System identification on the F1TENTH platform. The ongoing work is adding new vehicle dynamic models to this simulation.

## Dynamic models

- **Selecting a model**: set `dynamic_model` in [f1tenth_gym_ros/config/sim.yaml](f1tenth_gym_ros/config/sim.yaml) (currently `'ks'`, `'st'` or `'mb'`; `'mb'` requires `vehicle_params: 'fullscale'`).
- **Model definitions**: [f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/__init__.py](f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/__init__.py) holds the `DynamicModel` enum, the `VehicleParameters` dataclass and the per-vehicle parameter sets (`F1TENTH_VEHICLE_PARAMETERS`, etc.).
- **Model implementations**: one file per model in the same folder, e.g. [kinematic.py](f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/kinematic.py) (`ks`) and [single_track.py](f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/single_track.py) (`st`).

### Adding a new model

1. Implement it in a new file under `dynamic_models/`, following the existing ones: an `@njit(cache=True)` function `vehicle_dynamics_<name>(x, u_init, params) -> f` returning the state derivative, plus `get_standardized_state_<name>(x)` returning `[x, y, steering_angle, speed, yaw, yaw_rate, slip_angle]`.
2. Register it in `dynamic_models/__init__.py` by importing the functions and extending every branch of `DynamicModel`: the enum value, `from_string`, `get_initial_state` (`state_dim` / `control_dim`), `f_dynamics`, and `get_standardized_state_fn`.
3. Select it via `dynamic_model` in `sim.yaml`, and update the comment there listing the supported values.

### Conventions to respect

- `params` reaches the dynamics functions as a flat `np.ndarray` indexed by position, in `VehicleParameters` field order (`mu`=0, `C_Sf`=1, `C_Sr`=2, `lf`=3, `lr`=4, `h`=5, `m`=6, `I`=7, `s_min`=8, `s_max`=9, `sv_min`=10, `sv_max`=11, `v_switch`=12, `a_max`=13, `v_min`=14, `v_max`=15, `width`=16, `length`=17). Do not reorder existing fields.
- `DynamicModel.parameter_count()` slices that array: only the first 18 fields (`_BASE_PARAMETER_COUNT`) are passed unless the model is `MB`. A new model needing extra parameters must add fields to `VehicleParameters` and adjust `parameter_count()`.
- State layout starts with `[x, y, steering_angle, velocity, yaw, ...]`; `get_initial_state` writes the pose into `state[0:2]` and `state[4]`.
- Control input is `[steering_velocity, longitudinal_acceleration]`, clipped inside the model with `steering_constraint` and `accl_constraints` from `utils.py`.
