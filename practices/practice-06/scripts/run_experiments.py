#!/usr/bin/env python3
import os
import sys
import time
import subprocess
import signal
import json
import glob
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image


def plot_results(results_dir, map_path):
    print("Generating plot for all 5 runs...")
    json_files = sorted(glob.glob(os.path.join(results_dir, "run_*.json")))
    if not json_files:
        print("No run results found to plot!")
        return

    ref_img = Image.open(map_path)
    ref_arr = np.flipud(np.array(ref_img))

    fig, axes = plt.subplots(1, 5, figsize=(25, 5))
    plt.subplots_adjust(wspace=0.25)

    for idx, jf in enumerate(json_files[:5]):
        ax = axes[idx]
        with open(jf, "r") as f:
            d = json.load(f)

        # Plot map
        ax.imshow(ref_arr, cmap="gray", extent=[-3.03, 3.03, -3.03, 3.03], origin="lower")

        # Plot waypoints
        wps = np.array(d["waypoints"])
        closed_wps = np.vstack([wps, wps[0]])
        ax.plot(closed_wps[:, 0], closed_wps[:, 1], "r--", lw=1.5, label="Маршрут")
        for w_idx, (wx, wy) in enumerate(wps, start=1):
            ax.plot(wx, wy, "ro", markersize=7)
            ax.text(wx + 0.12, wy + 0.12, f"P{w_idx}", color="red", fontsize=11, fontweight="bold")

        # Plot trajectory
        traj = np.array(d["trajectory"])
        if len(traj) > 0:
            ax.plot(traj[:, 0], traj[:, 1], "b-", lw=2, label="Траектория GT")
            ax.plot(traj[0, 0], traj[0, 1], "go", markersize=8, label="Старт")

        run_num = d.get("run_id", idx + 1)
        run_st = d.get("status", "UNKNOWN")
        ax.set_title(f"Запуск {run_num} ({run_st})", fontsize=12, fontweight="bold")
        ax.set_xlabel("X, м", fontsize=10)
        ax.set_ylabel("Y, м", fontsize=10)
        ax.set_xlim(-2.5, 2.5)
        ax.set_ylim(-2.5, 2.5)
        ax.set_aspect("equal")
        ax.grid(True, linestyle=":", alpha=0.5)
        if idx == 0:
            ax.legend(loc="upper right", fontsize=9)

    out_png = os.path.join(results_dir, "trajectories.png")
    plt.savefig(out_png, dpi=200, bbox_inches="tight")
    plt.close()
    print(f"Plot saved to: {out_png}")


def main():
    package_dir = "/home/anvar/practices_ws/src/practice-06"
    results_dir = os.path.join(package_dir, "results")
    os.makedirs(results_dir, exist_ok=True)
    map_png = os.path.join(package_dir, "maps", "map.png")

    num_runs = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    print(f"Starting {num_runs} autonomous Nav2 experiments...")

    # 1. Start simulation & Nav2 launch
    print("Launching Webots and Nav2 stack...")
    launch_proc = subprocess.Popen(
        ["ros2", "launch", "practice_06", "spawn_robot.launch.py", "use_rviz:=false"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )

    try:
        # 2. Wait until bt_navigator is ACTIVE
        print("Waiting for Nav2 bt_navigator to become active...")
        active = False
        for sec in range(1, 40):
            chk = subprocess.run(
                ["ros2", "service", "call", "/bt_navigator/get_state", "lifecycle_msgs/srv/GetState", "{}"],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
            )
            if "id=3" in chk.stdout or "label='active'" in chk.stdout:
                active = True
                print(f"Nav2 stack is ACTIVE at {sec}s!")
                break
            time.sleep(1.0)

        if not active:
            print("WARNING: Nav2 activation wait timed out, trying to proceed...")

        # 3. Run all experiments in sequence
        for run_id in range(1, num_runs + 1):
            print(f"\n==========================================")
            print(f"=== ЗАПУСК {run_id} ИЗ {num_runs} ===")
            print(f"==========================================")
            try:
                subprocess.run(
                    ["ros2", "run", "practice_06", "experiment_runner", str(run_id), results_dir, "--ros-args", "-p", "use_sim_time:=true"],
                    check=True,
                    timeout=140,
                )
            except subprocess.TimeoutExpired:
                print(f"Run {run_id} timed out!")
            except Exception as e:
                print(f"Run {run_id} error: {e}")

            time.sleep(2.0)

    finally:
        # 4. Clean shutdown of launch
        print("Stopping simulation and Nav2 nodes...")
        try:
            os.killpg(os.getpgid(launch_proc.pid), signal.SIGINT)
            launch_proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(launch_proc.pid), signal.SIGKILL)
            except Exception:
                pass

        subprocess.run(["pkill", "-9", "-f", "webots_controller"], stderr=subprocess.DEVNULL)
        subprocess.run(["pkill", "-9", "-f", "spawner"], stderr=subprocess.DEVNULL)
        subprocess.run(["pkill", "-9", "-f", "ros2"], stderr=subprocess.DEVNULL)

    # Plot all results
    plot_results(results_dir, map_png)
    print("\nAll experiments finished successfully!")


if __name__ == "__main__":
    main()
