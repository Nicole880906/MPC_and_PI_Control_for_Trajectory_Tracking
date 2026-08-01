from time import time
import numpy as np
import utils
import trajectories
from mpc import MPC
from pi import PI, config_pi
from p_controller import PController

controller_type = "pi"  # "mpc", "pi", or "p"
# trajectory_name : "circle", "ellipse", "rounded_rectangle", "lissajous"
trajectory_name = "lissajous"
use_obstacles_on_trajectory = True
pi_iters = 10


def main(trajectory_name):
    # Params
    traj = trajectories.TRAJECTORIES[trajectory_name]
    if use_obstacles_on_trajectory:
        # Put one or two obstacles near (not exactly on) the selected trajectory.
        obstacles = trajectories.obstacles_on_trajectory(
            traj,
            sample_steps=(15, 70),
            radius=0.35,
            lateral_offsets=(0.3, -0.25),
        )
    else:
        obstacles = np.array([
            [2.35, 0.95, 0.5],
            [-2.35, -0.95, 0.5],
            [1.0, 0.0, 0.5],
            [-1.0, 0.0, 0.5],
        ])

    ref_traj = []
    error_trans = 0.0
    error_rot = 0.0
    car_states = []
    times = []

    # Start main loop
    main_loop = time()  # return time in sec

    # Initialize state
    cur_state = trajectories.get_initial_state(traj)
    cur_iter = 0

    if controller_type == "mpc":
        controller = MPC(obstacles=obstacles, traj=traj)
    elif controller_type == "pi":
        config = config_pi(obstacles, traj=traj)
        controller = PI(config)
        print("Running offline PI (this may take several minutes)...")
        controller.compute_policy(num_iters=pi_iters)
    elif controller_type == "p":
        controller = PController()
    else:
        raise ValueError(f"Unknown controller_type: {controller_type}")

    # Main loop
    while cur_iter * utils.time_step < utils.sim_time:
        t1 = time()
        cur_ref = traj(cur_iter)
        ref_traj.append(cur_ref)
        car_states.append(cur_state)

        control = controller(cur_iter, cur_state, cur_ref)

        next_state = utils.car_next_state(utils.time_step, cur_state, control, noise=True)

        # Update current state
        cur_state = next_state
        # Loop time
        t2 = utils.time()
        print("Iteration: ", cur_iter)
        print("Time: ", t2 - t1)
        times.append(t2 - t1)
        cur_err = cur_state - cur_ref
        cur_err[2] = np.arctan2(np.sin(cur_err[2]), np.cos(cur_err[2]))
        error_trans = error_trans + np.linalg.norm(cur_err[:2])
        error_rot = error_rot + np.abs(cur_err[2])
        print("Error: ", cur_err)
        print("Error translation: ", error_trans)
        print("Error rotation: ", error_rot)
        print("================================================")
        cur_iter = cur_iter + 1

    main_loop_time = time()
    print("\n\n")
    print("Total time: ", main_loop_time - main_loop)
    print("Average iteration time: ", np.array(times).mean() * 1000, "ms")
    print("Final error translation: ", error_trans)
    print("Final error rotation: ", error_rot)
    print("================================================")

    # Visualization
    ref_traj = np.array(ref_traj)
    car_states = np.array(car_states)
    times = np.array(times)
    utils.plot_trajectory(
        car_states,
        ref_traj,
        obstacles,
        times,
        utils.time_step,
        save=True,
        method_name=controller_type,
        trajectory_name=trajectory_name,
        avg_iter_time_ms=np.array(times).mean() * 1000,
        error_trans=error_trans,
        error_rot=error_rot,
    )


if __name__ == "__main__":
    if controller_type == "p" or controller_type == "mpc":
        for name in ["circle", "ellipse", "rounded_rectangle", "lissajous"]:
            main(name)
    elif controller_type == "pi":
        main(trajectory_name)
