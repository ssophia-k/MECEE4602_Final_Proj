"""
Experiment runner: every combination of
    stiffness x payload x target x seed x controller
and save one row per run to a CSV. Figures are made separately from the CSV,
so restyling a plot never requires rerunning the simulation.

Fairness: for a given (stiffness, payload, target, seed) every controller gets a
robot with the SAME random seed, so they face the same locking noise.

Run:  python experiment.py            (full experiment, writes results/results.csv)
      python experiment.py --quick    (2 seeds, for checking that everything works)
"""
import argparse
import os
import time

import numpy as np
import pandas as pd

import parameters as P
from camera import Camera
from controllers import ClosedLoopController, OpenLoopController, OracleController
from model import Model

CONTROLLER_NAMES = ["open loop (rigid)", "open loop (100 g)", "oracle", "closed loop"]


def make_controller(name, payload, stiffness, seed):
    """Build a controller.
        open loop (rigid)  : the paper's approach, assumes locks don't sag
        open loop (100 g)  : pre-compensates sag assuming the NOMINAL payload (true stiffness)
        oracle             : pre-compensates sag knowing the TRUE payload and stiffness
        closed loop        : knows neither; measures with the camera and corrects
    """
    if name == "open loop (rigid)":
        return OpenLoopController()
    if name == "open loop (100 g)":
        return OracleController(payload=P.nominal_payload, lock_stiffness=stiffness)
    if name == "oracle":
        return OracleController(payload=payload, lock_stiffness=stiffness)
    if name == "closed loop":
        return ClosedLoopController(camera=Camera(seed=10_000 + seed))  # camera has its own seed
    raise ValueError(name)


def make_true_robot(payload, stiffness, seed):
    """The imperfect robot: real payload, flexible locks, random locking error."""
    return Model(payload=payload, lock_stiffness=stiffness,
                 lock_noise_std=P.true_lock_noise_std, seed=seed)


def run_one(controller_name, target_name, payload, stiffness, seed):
    """One run -> one row (dict) of results."""
    target = np.array(P.targets[target_name])
    robot = make_true_robot(payload, stiffness, seed)
    controller = make_controller(controller_name, payload, stiffness, seed)
    result = controller.run(target, robot)
    return {
        "controller": controller_name,
        "target": target_name,
        "target_x": target[0],
        "target_y": target[1],
        "payload_g": 1000 * payload,
        "stiffness": stiffness,
        "seed": seed,
        "reachable": result.reachable,
        "error_mm": 1000 * result.error,
        "final_x": np.nan if result.final_ee is None else result.final_ee[0],
        "final_y": np.nan if result.final_ee is None else result.final_ee[1],
        "lock_count": result.lock_count,
        "extra_locks": result.lock_count - 2,
        "levels": " ".join(result.levels),      # e.g. "L0 L1 L0" (empty for open loop / oracle)
        "n_L0": result.levels.count("L0"),
        "n_L1": result.levels.count("L1"),
        "n_L2": result.levels.count("L2"),
        "converged": result.converged,
        "measured_error_mm": np.nan if result.measured_error is None else 1000 * result.measured_error,
    }


def run_experiment(stiffnesses=None, payloads=None, target_names=None, n_seeds=None,
                   controllers=None, verbose=True):
    stiffnesses = P.stiffness_sweep if stiffnesses is None else stiffnesses
    payloads = P.payload_sweep if payloads is None else payloads
    target_names = list(P.targets) if target_names is None else target_names
    n_seeds = P.n_seeds if n_seeds is None else n_seeds
    controllers = CONTROLLER_NAMES if controllers is None else controllers

    rows = []
    total = len(stiffnesses) * len(payloads) * len(target_names) * n_seeds * len(controllers)
    start = time.time()
    for stiffness in stiffnesses:
        for payload in payloads:
            for target_name in target_names:
                for seed in range(n_seeds):
                    for controller_name in controllers:
                        rows.append(run_one(controller_name, target_name, payload, stiffness, seed))
            if verbose:
                print(f"  k={stiffness:<4} payload={1000 * payload:5.0f} g   "
                      f"{len(rows)}/{total} runs   {time.time() - start:6.1f} s")
    return pd.DataFrame(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--quick", action="store_true", help="2 seeds, to check everything works")
    parser.add_argument("--out", default="results/results.csv")
    args = parser.parse_args()

    df = run_experiment(n_seeds=2 if args.quick else None)

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    df.to_csv(args.out, index=False)
    print(f"\nsaved {len(df)} runs to {args.out}")

    # quick summary at the main stiffness
    main = df[df.stiffness == P.true_lock_stiffness]
    print(f"\nmean error [mm] at k = {P.true_lock_stiffness}:")
    print(main.pivot_table(index="payload_g", columns="controller", values="error_mm").round(2))