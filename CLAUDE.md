# F1TenthSim

## Project goal

System identification on the F1TENTH platform. The ongoing work is adding new vehicle dynamic models to this simulation.

## Dynamic models

- **Selecting a model**: set `dynamic_model` in [f1tenth_gym_ros/config/sim.yaml](f1tenth_gym_ros/config/sim.yaml) (currently `'ks'`, `'st'`, `'mb'`, `'ot'` or `'std'`; `'mb'` requires `vehicle_params: 'fullscale'`, `'std'` requires `f1tenth` or `fullscale`).
- **Model definitions**: [f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/__init__.py](f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/__init__.py) holds the `DynamicModel` enum, the `VehicleParameters` dataclass and the per-vehicle parameter sets (`F1TENTH_VEHICLE_PARAMETERS`, etc.).
- **Model implementations**: one file per model in the same folder, e.g. [kinematic.py](f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/kinematic.py) (`ks`), [single_track.py](f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/single_track.py) (`st`) and [single_track_drift.py](f1tenth_gym_ros/f1tenth_gym/f1tenth_gym/envs/dynamic_models/single_track_drift.py) (`std`).

### Tire models

- Models with wheel dynamics (`std`, `mb`; `DynamicModel.uses_tire_model`) get their tire forces from `tire_forces(kappa, alpha, gamma, F_z, params, rear_axle)` in [multi_body/tire_model.py](f1tenth_gym/f1tenth_gym/envs/dynamic_models/multi_body/tire_model.py), which dispatches on the `tire_model` parameter: Pacejka magic formula (combined slip, `tire_p*`/`tire_r*` params, in `tire_model.py`) or Dugoff (`mu`, `dugoff_c_x`, per-axle `dugoff_c_alpha_f`/`dugoff_c_alpha_r` at indices 89/90 as an effective way to account for camber/toe per axle, stiffnesses normalized by `F_z`; camber/toe not modelled explicitly), in its own file [multi_body/dugoff.py](f1tenth_gym/f1tenth_gym/envs/dynamic_models/multi_body/dugoff.py).
- `tire_forces` takes the CommonRoad/Pacejka conventions (`kappa` positive when braking, `F_y ~ -C*alpha`). `dugoff.py` uses Dugoff's own conventions (`sigma` traction-positive slip ratio, `F_y ~ +C*alpha`); `tire_forces` converts (`sigma = -kappa`, `alpha -> -alpha`). Keep the two models' conventions separate.
- Selected with `tire_model: 'pacejka' | 'dugoff'` in `sim.yaml`; the bridge writes `TireModel` into `VehicleParameters.tire_model` (float code at index 87) and checks the chosen model's parameters are defined.
- `drivetrain_coupled` (index 91, read by position in `single_track_drift.py`): 1.0 when the axles are mechanically tied (no center differential, as on the f1tenth car). `std` then forces `omega_f == omega_r` and ignores `T_sb`/`T_se`. Leaving the axles independent on the f1tenth lets the rear lock alone under braking, which makes the car spin.
- Dugoff load sensitivity: `dugoff_load_sensitivity` (e, index 92) and `dugoff_f_z0` (nominal axle load, index 93). `dugoff_forces_from_params` evaluates the tire at `F_z0^e * F_z^(1-e)`; e = 0 is off. Without it, grip is exactly proportional to load, the car is neutral at the limit and spins on any braking in a corner.
- `std` load transfer uses the commanded acceleration clamped to ±mu·g (the tires cannot decelerate the car harder).
- `std` in speed mode: the simulator (`wheel_speed_loop`) runs the speed PID on the mean wheel surface speed (`action.wheel_speed_action`) at every integrator substep, like the VESC speed loop, instead of on body speed once per step. Otherwise the wheels spin up or lock without bound once the tires saturate.
- The f1tenth parameter set only defines Dugoff coefficients (no Pacejka), so `std` on f1tenth requires `tire_model: 'dugoff'`.
- Numba `cache=True` does not invalidate a cached function when a function it calls changes in another file (e.g. editing `dugoff.py` leaves `tire_model.py`'s cached `tire_forces` stale). Delete the `*.nbi`/`*.nbc` files under `f1tenth_gym/` after such edits.
- A new tire-dependent model should call `tire_forces` rather than the `formula_*` functions directly, so it supports both.

### Adding a new model

1. Implement it in a new file under `dynamic_models/`, following the existing ones: an `@njit(cache=True)` function `vehicle_dynamics_<name>(x, u_init, params) -> f` returning the state derivative, plus `get_standardized_state_<name>(x)` returning `[x, y, steering_angle, speed, yaw, yaw_rate, slip_angle]`.
2. Register it in `dynamic_models/__init__.py` by importing the functions and extending every branch of `DynamicModel`: the enum value, `from_string`, `get_initial_state` (`state_dim` / `control_dim`), `f_dynamics`, and `get_standardized_state_fn`.
3. Select it via `dynamic_model` in `sim.yaml`, and update the comment there listing the supported values.

### Conventions to respect

- `params` reaches the dynamics functions as a flat `np.ndarray` indexed by position, in `VehicleParameters` field order (`mu`=0, `C_Sf`=1, `C_Sr`=2, `lf`=3, `lr`=4, `h`=5, `m`=6, `I`=7, `s_min`=8, `s_max`=9, `sv_min`=10, `sv_max`=11, `v_switch`=12, `a_max`=13, `v_min`=14, `v_max`=15, `width`=16, `length`=17). Do not reorder existing fields.
- `DynamicModel.parameter_count()` slices that array: only the first 18 fields (`_BASE_PARAMETER_COUNT`) are passed unless the model is `MB` or `STD`. A new model needing extra parameters must add fields to `VehicleParameters` and adjust `parameter_count()`.
- State layout starts with `[x, y, steering_angle, velocity, yaw, ...]`; `get_initial_state` writes the pose into `state[0:2]` and `state[4]`.
- Control input is `[steering_velocity, longitudinal_acceleration]`, clipped inside the model with `steering_constraint` and `accl_constraints` from `utils.py`.
