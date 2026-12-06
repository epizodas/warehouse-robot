import argparse
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "controllers", "common"))

import site_plan

WORLD = os.path.join(ROOT, "worlds", "warehouse.wbt")


def run(scenario, seed, port, time_limit):
    env = dict(os.environ, WAREHOUSE_SCENARIO=scenario, WAREHOUSE_SEED=str(seed), WAREHOUSE_BATCH="1",
               WAREHOUSE_TIME_LIMIT=str(time_limit))
    cmd = ["webots", "--batch", "--minimize", "--mode=fast", "--no-rendering", "--stdout", "--stderr",
           f"--port={port}", WORLD]
    try:
        out = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=time_limit * 2 + 120).stdout
    except subprocess.TimeoutExpired:
        return f"{scenario}-{seed}: Webots did not finish (timeout)"
    summary = [line for line in out.splitlines() if "finished at" in line]
    return summary[-1] if summary else f"{scenario}-{seed}: no result (see Webots output)"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scenarios", nargs="*", default=list(site_plan.SCENARIOS))
    parser.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3])
    parser.add_argument("--jobs", type=int, default=2, help="simulations at the same time")
    parser.add_argument("--time-limit", type=int, default=900, help="simulated seconds per run")
    args = parser.parse_args()
    runs = [(sc, seed) for sc in args.scenarios for seed in args.seeds]
    print(f"{len(runs)} runs, {args.jobs} at a time")
    with ThreadPoolExecutor(args.jobs) as pool:
        futures = [pool.submit(run, sc, seed, 1500 + k, args.time_limit) for k, (sc, seed) in enumerate(runs)]
        for future in futures:
            print(future.result(), flush=True)


if __name__ == "__main__":
    main()
