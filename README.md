# MPC and PI Control for Trajectory Tracking

This project implements safe trajectory tracking for a differential-drive robot under bounded controls, Gaussian process noise, and obstacle avoidance. The problem is posed in tracking-error coordinates relative to a reference path.

We compare three controllers:

| Controller | Approach |
|------------|----------|
| **MPC (CEC)** | Certainty-equivalent control via model predictive control: at each step, solve a finite-horizon nonlinear program (CasADi / IPOPT) with disturbances replaced by their means. Handles continuous states and constraints online. |
| **PI** | Offline policy iteration on a discretized error-state grid (policy evaluation + improvement), then fast online table lookup. |
| **P** | Simple proportional baseline for comparison. |

## File Structure

```text
MPC_and_PI_Control_for_Trajectory_Tracking/
├── code/
│   ├── main.py              # Simulation loop, controller / trajectory selection
│   ├── mpc.py               # Model predictive control (CasADi / IPOPT)
│   ├── pi.py                # Policy iteration (offline MDP + online lookup)
│   ├── value_function.py    # Grid value function used by PI
│   ├── p_controller.py      # Proportional baseline controller
│   ├── trajectories.py      # Reference paths + on-path obstacle helper
│   └── utils.py             # Unicycle dynamics, noise, visualization
├── assets/
│   ├── car.png              # Sprite used in plots
│   └── generate_car_sprite.py
├── output/                  # Cached PI policies / values
├── gif/                     # Saved animations
├── requirements.txt
└── README.md
```

## Requirements

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Tested with **Python 3.10**. Main packages: `numpy`, `matplotlib`, `scipy`, `tqdm`, `casadi`, `Pillow`.

## Getting started

1. Configure the run at the top of `code/main.py`:

```python
controller_type = "mpc"          # "mpc", "pi", or "p"
trajectory_name = "ellipse"      # circle | ellipse | rounded_rectangle | lissajous
use_obstacles_on_trajectory = True
pi_iters = 10
```

| Setting | Role |
|---------|------|
| `controller_type` | Which controller to run |
| `trajectory_name` | Reference path (used by PI; MPC / P loop over all paths) |
| `use_obstacles_on_trajectory` | Place obstacles near the path (`True`) or use a fixed set (`False`) |
| `pi_iters` | Number of offline PI iterations |

2. Run the simulation:

```bash
cd code
python3 main.py
```

- **MPC / P**: loops over all four trajectories and saves animations under `gif/`.
- **PI**: trains (or loads a cached policy) for `trajectory_name`, then simulates. The first run for a new trajectory / obstacle set can take several minutes; later runs load `output/pi_policy_*.npy`.

3. Notes:

- Force PI recompute: `controller.compute_policy(num_iters=pi_iters, force_recompute=True)`.
- GIF export uses Pillow (`writer="pillow"`), so ffmpeg is not required.
- Cumulative tracking errors grow with `utils.sim_time` and depend on obstacle placement.

## Results

### P controller

| Circle | Ellipse |
|--------|---------|
| ![P circle](gif/p_circle.gif) | ![P ellipse](gif/p_ellipse.gif) |

| Rounded rectangle | Lissajous |
|-------------------|-----------|
| ![P rounded](gif/p_rounded_rectangle.gif) | ![P lissajous](gif/p_lissajous.gif) |

### MPC

| Circle | Ellipse |
|--------|---------|
| ![MPC circle](gif/mpc_circle.gif) | ![MPC ellipse](gif/mpc_ellipse.gif) |

| Rounded rectangle | Lissajous |
|-------------------|-----------|
| ![MPC rounded](gif/mpc_rounded_rectangle.gif) | ![MPC lissajous](gif/mpc_lissajous.gif) |

### PI

| Circle | Ellipse |
|--------|---------|
| ![PI circle](gif/pi_circle.gif) | ![PI ellipse](gif/pi_ellipse.gif) |

| Rounded rectangle | Lissajous |
|-------------------|-----------|
| ![PI rounded](gif/pi_rounded_rectangle.gif) | ![PI lissajous](gif/pi_lissajous.gif) |
