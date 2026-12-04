# Quadcopter Pendulum

The goal of this project is to design a controller in Simulink that flies a quadcopter, with an
inverted pendulum balanced on top of it, through a sequence of waypoints as quickly as possible.

The plant is the full nonlinear 14-state model:

| States | Meaning |
|---|---|
| 1–3 | position `x, y, z` |
| 4–6 | velocity `ẋ, ẏ, ż` |
| 7–9 | attitude `φ, θ, ψ` (roll, pitch, yaw) |
| 10–12 | body rates `p, q, r` |
| 13–14 | pendulum angle and rate `α, α̇` |

The inputs are total thrust and the three body torques. When an observer is used, only the
6 outputs `x, y, z, φ, θ, ψ` are measured.

---

## Running the controllers: `drone_simulation.mlx`

`drone_simulation.mlx` (in the project root) is the main script. It loads the parameters,
selects a controller, runs the waypoint mission in Simulink and plots the result.

### Quick start

1. Open `drone_simulation.mlx` in MATLAB. Make the project root the current folder, or let
   MATLAB change to it when asked.
2. In the **Select Controller** section, set `ctrlType` to one of the options below:
   ```matlab
   ctrlType = "eigval_ekf";   % "eigval" | "lqr" | "lqr_observer" | "eigval_observer" | "eigval_ekf" | "lqr_ekf"
   ```
3. Click **Run** (or run each section in order). The script prints
   `Time to move through waypoints: ...` and plots the position history and all 14 states and
   4 inputs.

You don't need to set any paths. The first section calls `setup_paths`, which adds every
project folder to the MATLAB path. Every `.mat` file is loaded with an explicit path built from
the project root.

### Controller options

| `ctrlType` | Gain `K` | State used by the controller | Simulink model | `dmax` | Mission time |
|---|---|---|---|---|---|
| `"eigval"` | eigenvalue placement (`eigval_controller.mat`) | true state (full-state feedback) | `drone_waypoint` | 2 | 35.5 s |
| `"lqr"` | LQR (`lqr_controller.mat`) | true state (full-state feedback) | `drone_waypoint` | 2 | 55.9 s |
| `"lqr_observer"` | LQR (`lqr_observer.mat`) | linear Kalman observer estimate | `drone_waypoint` | 0.35 | 146.4 s |
| `"eigval_observer"` | eigenvalue placement, retuned for the observer (`eigval_observer_controller.mat`) | linear Kalman observer estimate | `drone_waypoint` | 0.275 | 172.9 s |
| `"eigval_ekf"` | eigenvalue placement (`eigval_controller.mat`) | Extended Kalman Filter estimate | `drone_waypoint_ekf` | 1.3 | **44.3 s** |
| `"lqr_ekf"` | LQR (`lqr_controller.mat`) | Extended Kalman Filter estimate | `drone_waypoint_ekf` | 1.3 | 59.1 s |

Mission times are from the current files, with the drone starting at rest at the origin. The
drone advances to the next waypoint once it is within 1 mm of the current one.

**Full-state feedback** (`eigval`, `lqr`) assumes every state is measured. It is the fastest
option and serves as the baseline.

**Linear observer** (`lqr_observer`, `eigval_observer`) uses a discrete Kalman observer, run
at `Ts = 0.01` s:

```
x̂[k+1] = Ad x̂[k] + Bd (u − U) + Ld (y − C x̂[k])
```

- `Ld` comes from `dlqe` with loop-transfer recovery (`W = 1e4·Bd·Bd' + 1e-4·I`, `V = I`). It
  is stored in `lqr_observer.mat` and is shared by both observer cases.
- The observer's model is linearized at hover, so its estimate drifts at large tilt or large
  pendulum swing. That is why these cases need a small `dmax`.

**Extended Kalman Filter** (`eigval_ekf`, `lqr_ekf`) replaces the linear observer with
`ekf_observer.m`, a MATLAB Function block in `drone_waypoint_ekf.slx`. Each step it:

1. predicts with the full nonlinear drone model and the previous applied input;
2. re-linearizes around the current estimate to update its covariance;
3. corrects with the 6 measurements.

Because its model stays accurate at aggressive flight, it can use the fast full-state gains
with `dmax = 1.3`.

### What `dmax` does

The waypoint block clamps the reference handed to the controller to at most `dmax` metres
from the drone's current (estimated) position. A larger `dmax` means a larger position error,
which means more tilt and a faster cruise.

- The default `dmax = 2` is set in the **Load Parameters** section.
- The observer and EKF cases override it inside their `case` blocks with the largest value
  that still completes the mission reliably.

Raising those values above what is in the table makes the observer-based loops diverge.

### Script sections

| Section | What it does |
|---|---|
| Load Parameters | runs `setup_paths`; loads `parameters.mat` (as `p` and `parameters`) and `linear_system.mat`; sets hover input `U`, initial states `x0`/`xhat0` and default `dmax` |
| Select Controller | sets `mdl`, `K`, `useObs`, `L`/`Ld`, `dmax` (and `obsParams` for the EKF) for the chosen `ctrlType`; builds the discrete observer matrices `A_obs`, `B_obs`, `C_obs`, `D_obs` and `Bd` |
| Run Model | `out = sim(mdl, 'StopTime', '500')`; collects `t`, `X`, `U_out` (and `Xhat` when an observer is used) |
| Plots | prints the mission time, plots `x, y, z` and calls `plot_lin_sys` for all states and inputs |
| Create and Save Video | heading only for now; add `dronePendulumSimulation2(X, t, p)` here to animate the run and save `Visualization/drone_pendulum2.mp4` |

### Changing gains

The `.mat` gain files are generated by the scripts in `Controllers/`. After editing weights
or poles, rerun the matching script, then rerun `drone_simulation.mlx`:

| To change | Edit and run | Writes |
|---|---|---|
| physical parameters / waypoints | `Parameters/load_params.m` | `Parameters/parameters.mat` |
| linearization (after changing parameters) | `Models/linear_system.m` | `Models/linear_system.mat` |
| full-state LQR weights | `Controllers/lqr_controller.m` | `Controllers/lqr_controller.mat` |
| LQR-with-observer weights and observer gain `Ld` | `Controllers/lqr_with_observer.m` | `Controllers/lqr_observer.mat` |
| eigenvalue-placement poles (both pole sets) | `Controllers/eigenvalue_placement.m` | `Controllers/eigval_controller.mat`, `Controllers/eigval_observer_controller.mat` |

Run these in the order listed when changing something upstream. For example, after editing
parameters, regenerate `linear_system.mat` before the controller scripts.

---

## Folder structure

```
Quadcopter-Pendulum/
├── drone_simulation.mlx     main script: pick a controller and fly the waypoint mission
├── setup_paths.m            adds the project folders to the MATLAB path (called by the scripts)
├── rtwTargetInfo.m          registers the MSVC 2026 (v18) compiler toolchain for Simulink
├── ms_vc_nmake_win64_v18.0.mat   toolchain definition created by rtwTargetInfo.m
├── Controllers/
├── Models/
├── Parameters/
├── Testing Scripts/
└── Visualization/
```

### `Controllers/` — controller design scripts and saved gains
| File | Contents |
|---|---|
| `lqr_controller.m` | full-state LQR design (`Q`, `R` weights), step-response checks; saves `lqr_controller.mat` |
| `lqr_with_observer.m` | LQR gain tuned for use with the observer plus the observer design: continuous `L` (pole placement) and the discrete Kalman/LTR gain `Ld` used in Simulink; saves `lqr_observer.mat` (`K`, `L`, `Ld`, `C`, `Ts`) |
| `eigenvalue_placement.m` | pole placement on the 4 decoupled subsystems (z, y, x + pendulum, yaw); one pole set for full-state feedback and a slower, better-damped set for use with the observer; saves both `.mat` files |
| `lqr_controller.mat`, `lqr_observer.mat`, `eigval_controller.mat`, `eigval_observer_controller.mat` | saved gains loaded by `drone_simulation.mlx` |

### `Models/` — Simulink models and the plant model
| File | Contents |
|---|---|
| `drone_waypoint.slx` | **main closed-loop model**: waypoint selector (with the `dmax` clamp and waypoint counter), `u = K(r − x̂) + U`, actuator saturation, nonlinear drone, and the discrete linear observer (Discrete State-Space block, switched in by `useObs`) |
| `drone_waypoint_ekf.slx` | same as `drone_waypoint.slx` with the linear observer replaced by the `EKF` MATLAB Function block and a Unit Delay on the applied input |
| `ekf_observer.m` | the EKF code, for reference; the Simulink block holds its own copy, so edit the block to change the filter |
| `drone.slx` | open-loop nonlinear drone + pendulum plant |
| `eigval_drone.slx`, `lqr_drone.slx`, `lqr_observer_drone.slx` | earlier single-target closed-loop test models used by `Testing Scripts/drone_testing.mlx` |
| `waypoint.slx`, `counter.slx` | standalone development models of the waypoint-selection and counter logic |
| `linear_system.m` | linearizes the nonlinear model about hover; saves `linear_system.mat` (`sys` with `A`, `B`, `C`, `D`) |

### `Parameters/` — physical parameters
| File | Contents |
|---|---|
| `load_params.m` | defines the parameter struct `p` (masses, inertias, pendulum length, drag, rotor limits, sample time `Ts`, waypoints `wp` and their count `nwp`); saves `parameters.mat` |
| `parameters.mat` | saved `p`, loaded by every script and used by the Simulink models |

### `Testing Scripts/` — test scripts and plotting helpers
| File | Contents |
|---|---|
| `drone_testing.mlx` | step-response tests: open-loop nonlinear pendulum response, then the eigenvalue, LQR and LQR-with-observer controllers on single-target models |
| `optimal_waypoints.mlx` | brute-force search over all waypoint orders (minimizes x travel, then 3-D distance); prints a ready-to-paste `p.wp` |
| `plot_lin_sys.m` | plots states and inputs grouped by type (used by most scripts) |
| `plot_lin_sys_observer.m` | same, with observer estimates overlaid |

### `Visualization/` — animation
| File | Contents |
|---|---|
| `dronePendulumSimulation.m`, `dronePendulumSimulation2.m` | 3-D animation of the drone and pendulum from a state history; version 2 also draws the waypoints. Both save an `.mp4` into this folder |
| `drone_pendulum.mp4`, `drone_pendulum2.mp4` | rendered videos |

---

## Known limitations

- **Mass error.** None of the controllers have integral action. A plant-mass error leaves a
  steady altitude offset larger than the 1 mm arrival tolerance, so the mission never
  finishes. Inertia errors of ±20% and pendulum-length errors of ±10% are tolerated. The one
  exception is `eigval_ekf` with a pendulum 10% shorter than modeled, which finishes but slows
  to about 91 s.
- **The LQR-with-observer section of `drone_testing.mlx`** uses `lqr_observer_drone.slx`. That
  older model was built for an observer that measured all 14 states. It does not work with the
  current 6-measurement `L` in `lqr_observer.mat`. Use `drone_simulation.mlx` with
  `ctrlType = "lqr_observer"` instead.
