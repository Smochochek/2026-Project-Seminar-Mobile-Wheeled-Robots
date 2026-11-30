import os, sys, math, json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

def euler_from_quaternion(x, y, z, w):
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)

def normalize_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi

def compose_2d(p1, p2):
    x1, y1, th1 = p1
    x2, y2, th2 = p2
    x = x1 + x2 * math.cos(th1) - y2 * math.sin(th1)
    y = y1 + x2 * math.sin(th1) + y2 * math.cos(th1)
    th = normalize_angle(th1 + th2)
    return (x, y, th)

def read_bag_data(bag_dir):
    print(f"Reading bag: {bag_dir} ...")
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap")
    converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    reader.open(storage_options, converter_options)

    tf_msg_type = get_message("tf2_msgs/msg/TFMessage")
    map_msg_type = get_message("nav_msgs/msg/OccupancyGrid")

    gt_times = []
    gt_poses = []

    map_odom_times = []
    map_odom_poses = []

    odom_base_times = []
    odom_base_poses = []

    last_map_msg = None

    T_w_m = (0.0, -1.25, 0.0)
    T_w_o_init = (0.0, -1.25, 0.0)

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic in ["/tf", "/tf_static"]:
            msg = deserialize_message(data, tf_msg_type)
            for tr in msg.transforms:
                t_sec = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                p = tr.transform.translation
                q = tr.transform.rotation
                yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
                pose_2d = (p.x, p.y, yaw)

                p_id = tr.header.frame_id.strip("/")
                c_id = tr.child_frame_id.strip("/")

                if p_id == "world" and c_id == "base_link_gt":
                    gt_times.append(t_sec)
                    gt_poses.append(pose_2d)
                elif p_id == "map" and c_id == "odom":
                    map_odom_times.append(t_sec)
                    map_odom_poses.append(pose_2d)
                elif p_id == "odom" and (c_id in ["base_link", "base_footprint"]):
                    odom_base_times.append(t_sec)
                    odom_base_poses.append(pose_2d)
        elif topic == "/map":
            last_map_msg = deserialize_message(data, map_msg_type)

    gt_times = np.array(gt_times)
    gt_poses = np.array(gt_poses)
    map_odom_times = np.array(map_odom_times)
    map_odom_poses = np.array(map_odom_poses)
    odom_base_times = np.array(odom_base_times)
    odom_base_poses = np.array(odom_base_poses)

    # Sort & unique
    sort_idx = np.argsort(gt_times)
    gt_times = gt_times[sort_idx]
    gt_poses = gt_poses[sort_idx]
    _, u_idx = np.unique(gt_times, return_index=True)
    gt_times = gt_times[u_idx]
    gt_poses = gt_poses[u_idx]

    # Normalize relative time
    t0 = gt_times[0]
    rel_times = gt_times - t0

    # Interpolate pure odom
    odom_x_interp = np.interp(gt_times, odom_base_times, odom_base_poses[:, 0])
    odom_y_interp = np.interp(gt_times, odom_base_times, odom_base_poses[:, 1])
    odom_yaw_unwrap = np.unwrap(odom_base_poses[:, 2])
    odom_yaw_interp = np.interp(gt_times, odom_base_times, odom_yaw_unwrap)

    odom_in_world = []
    for i in range(len(gt_times)):
        p_o_b = (odom_x_interp[i], odom_y_interp[i], odom_yaw_interp[i])
        p_w_b = compose_2d(T_w_o_init, p_o_b)
        odom_in_world.append(p_w_b)
    odom_in_world = np.array(odom_in_world)

    # Interpolate map->odom
    if len(map_odom_times) > 0:
        mo_x_interp = np.interp(gt_times, map_odom_times, map_odom_poses[:, 0])
        mo_y_interp = np.interp(gt_times, map_odom_times, map_odom_poses[:, 1])
        mo_yaw_unwrap = np.unwrap(map_odom_poses[:, 2])
        mo_yaw_interp = np.interp(gt_times, map_odom_times, mo_yaw_unwrap)
    else:
        mo_x_interp = np.zeros_like(gt_times)
        mo_y_interp = np.zeros_like(gt_times)
        mo_yaw_interp = np.zeros_like(gt_times)

    slam_in_world = []
    for i in range(len(gt_times)):
        p_m_o = (mo_x_interp[i], mo_y_interp[i], mo_yaw_interp[i])
        p_o_b = (odom_x_interp[i], odom_y_interp[i], odom_yaw_interp[i])
        p_m_b = compose_2d(p_m_o, p_o_b)
        p_w_b = compose_2d(T_w_m, p_m_b)
        slam_in_world.append(p_w_b)
    slam_in_world = np.array(slam_in_world)

    return {
        "rel_times": rel_times,
        "gt": gt_poses,
        "odom": odom_in_world,
        "slam": slam_in_world,
        "last_map": last_map_msg
    }

base_dir = "/home/anvar/practices_ws/src/practice-05"
exp_names = ["exp1_noise0", "exp2_noise002", "exp3_noise01", "exp4_noise0_tuned"]
exp_labels = [
    "Эксп 1: дефолт, шум 0",
    "Эксп 2: дефолт, шум 0.02",
    "Эксп 3: дефолт, шум 0.1",
    "Эксп 4: тюнинг, шум 0"
]

data = {}
for name in exp_names:
    bag_path = os.path.join(base_dir, "bags", name)
    data[name] = read_bag_data(bag_path)

print("All bags parsed successfully!")

p_start = np.array([0.0, -1.25])

lap_windows = [(30, 50), (70, 95), (110, 135), (145, 175)]

for name, label in zip(exp_names, exp_labels):
    d = data[name]
    t = d["rel_times"]
    gt_xy = d["gt"][:, :2]
    dist_start = np.linalg.norm(gt_xy - p_start, axis=1)

    lap_indices = []
    lap_times = []
    for w_min, w_max in lap_windows:
        mask = (t >= w_min) & (t <= w_max)
        if np.any(mask):
            sub_indices = np.where(mask)[0]
            min_sub_idx = sub_indices[np.argmin(dist_start[mask])]
            lap_indices.append(min_sub_idx)
            lap_times.append(t[min_sub_idx])

    d["lap_indices"] = lap_indices
    d["lap_times"] = lap_times
    print(f"{name} lap times: {[round(x, 2) for x in lap_times]}")


print("\n=== ТАБЛИЦА 1: ATE_RMSE ===")
ate_results = {}
for name in exp_names:
    d = data[name]
    gt_xy = d["gt"][:, :2]
    slam_xy = d["slam"][:, :2]
    odom_xy = d["odom"][:, :2]

    err_slam = np.linalg.norm(slam_xy - gt_xy, axis=1)
    err_odom = np.linalg.norm(odom_xy - gt_xy, axis=1)

    rmse_slam = np.sqrt(np.mean(err_slam**2))
    rmse_odom = np.sqrt(np.mean(err_odom**2))
    ate_results[name] = (rmse_slam, rmse_odom)
    print(f"{name:20s} | SLAM ATE_RMSE: {rmse_slam:.4f} m | ODOM ATE_RMSE: {rmse_odom:.4f} m")

print("\n=== ТАБЛИЦА 2: ОШИБКИ ЗАМЫКАНИЯ ПЕТЛИ ===")
closure_results = {}
for name in exp_names:
    d = data[name]
    gt_xy = d["gt"][:, :2]
    slam_xy = d["slam"][:, :2]
    odom_xy = d["odom"][:, :2]

    closure_results[name] = []
    print(f"--- {name} ---")
    for lap_no, idx in enumerate(d["lap_indices"], start=1):
        gt_dist = np.linalg.norm(gt_xy[idx] - p_start)
        slam_err = np.linalg.norm(slam_xy[idx] - p_start)
        odom_err = np.linalg.norm(odom_xy[idx] - p_start)
        closure_results[name].append((gt_dist, odom_err, slam_err))
        print(f"Круг {lap_no} | GT от старта: {gt_dist:.4f} м | Odom замыкание: {odom_err:.4f} м | SLAM замыкание: {slam_err:.4f} м")


print("\n=== ТАБЛИЦА 3: СРАВНЕНИЕ КАРТ (COVERAGE & IOU) ===")
ref_img = Image.open(os.path.join(base_dir, "maps", "map.png"))
ref_arr = np.array(ref_img)
# Flip vertically because OccupancyGrid row 0 is at bottom (origin y), image row 0 is top
ref_arr = np.flipud(ref_arr)

# Reference map coordinates
ref_res = 0.01
ref_origin_x = -3.03
ref_origin_y = -3.03

# Inner evaluation bounding box: inside walls [-2.95, 2.95] x [-2.95, 2.95]
eval_min_x, eval_max_x = -3.0, 3.0
eval_min_y, eval_max_y = -3.0, 3.0

# Create comparison grid at resolution 0.02
grid_res = 0.02
gx = np.arange(eval_min_x, eval_max_x, grid_res)
gy = np.arange(eval_min_y, eval_max_y, grid_res)
GX, GY = np.meshgrid(gx, gy)

# Sample reference map on this grid
ref_px = np.clip(np.floor((GX - ref_origin_x) / ref_res).astype(int), 0, ref_arr.shape[1] - 1)
ref_py = np.clip(np.floor((GY - ref_origin_y) / ref_res).astype(int), 0, ref_arr.shape[0] - 1)
ref_sampled = ref_arr[ref_py, ref_px]

# In ref: < 50 is occupied (black), > 200 is free (white)
ref_occ = ref_sampled < 50
ref_free = ref_sampled > 200

map_metrics = {}

for name in exp_names:
    d = data[name]
    map_msg = d["last_map"]
    if map_msg is None:
        print(f"No map for {name}")
        continue

    m_w = map_msg.info.width
    m_h = map_msg.info.height
    m_res = map_msg.info.resolution
    m_ox = map_msg.info.origin.position.x
    m_oy = map_msg.info.origin.position.y

    m_data = np.array(map_msg.data, dtype=np.int8).reshape(m_h, m_w)

    # Convert grid points GX, GY (in world) to SLAM map frame
    # world -> map has y offset -1.25, so y_m = y_w + 1.25, x_m = x_w
    GX_m = GX
    GY_m = GY + 1.25

    # Pixel coords in SLAM map
    col = np.floor((GX_m - m_ox) / m_res).astype(int)
    row = np.floor((GY_m - m_oy) / m_res).astype(int)

    valid_mask = (col >= 0) & (col < m_w) & (row >= 0) & (row < m_h)
    slam_grid = np.full(GX.shape, -1, dtype=np.int8)
    slam_grid[valid_mask] = m_data[row[valid_mask], col[valid_mask]]

    # Known cells in comparison area
    known_mask = slam_grid != -1
    coverage = np.sum(known_mask) / slam_grid.size

    # Cells known in both maps:
    both_known = known_mask & (ref_occ | ref_free)

    slam_occ = slam_grid > 50
    slam_free = (slam_grid >= 0) & (slam_grid <= 25)

    # IoU on occupied cells:
    tp = np.sum(ref_occ & slam_occ & both_known)
    fp = np.sum(ref_free & slam_occ & both_known)
    fn = np.sum(ref_occ & slam_free & both_known)
    tn = np.sum(ref_free & slam_free & both_known)

    iou = tp / (tp + fp + fn) if (tp + fp + fn) > 0 else 0.0

    map_metrics[name] = {
        "coverage": coverage,
        "iou": iou,
        "tp": int(tp), "fp": int(fp), "fn": int(fn), "tn": int(tn),
        "slam_grid": slam_grid
    }
    print(f"{name:20s} | Coverage: {coverage*100:.2f}% | IoU: {iou*100:.2f}% (TP={tp}, FP={fp}, FN={fn})")


results_dir = os.path.join(base_dir, "results")
os.makedirs(results_dir, exist_ok=True)

# 1. Построение графиков ошибок положения и угла для каждого запуска
fig, axes = plt.subplots(4, 2, figsize=(15, 18), sharex="col")
plt.subplots_adjust(hspace=0.25, wspace=0.15)

for row, (name, label) in enumerate(zip(exp_names, exp_labels)):
    d = data[name]
    t = d["rel_times"]
    gt = d["gt"]
    slam = d["slam"]
    odom = d["odom"]

    # Pos error
    err_slam_pos = np.linalg.norm(slam[:, :2] - gt[:, :2], axis=1)
    err_odom_pos = np.linalg.norm(odom[:, :2] - gt[:, :2], axis=1)

    # Yaw error
    err_slam_yaw = np.abs([normalize_angle(s - g) for s, g in zip(slam[:, 2], gt[:, 2])])
    err_odom_yaw = np.abs([normalize_angle(o - g) for o, g in zip(odom[:, 2], gt[:, 2])])

    # Left: Pos error
    ax_p = axes[row, 0]
    ax_p.plot(t, err_odom_pos, label="Одометрия", color="orange", alpha=0.8, lw=1.5)
    ax_p.plot(t, err_slam_pos, label="SLAM", color="blue", lw=1.5)
    for l_idx, lt in enumerate(d["lap_times"], start=1):
        ax_p.axvline(lt, color="red", linestyle="--", alpha=0.6, label="Круг" if (row==0 and l_idx==1) else "")
        ax_p.text(lt, ax_p.get_ylim()[1]*0.85 if row>0 else 0.5, f"К{l_idx}", color="red", fontsize=9, ha="center")
    ax_p.set_ylabel("Ошибка XY, м", fontsize=11)
    ax_p.set_title(f"{label}: Ошибка положения", fontsize=12, fontweight="bold")
    ax_p.grid(True, linestyle=":", alpha=0.6)
    ax_p.legend(loc="upper left")

    # Right: Yaw error
    ax_y = axes[row, 1]
    ax_y.plot(t, err_odom_yaw, label="Одометрия", color="orange", alpha=0.8, lw=1.5)
    ax_y.plot(t, err_slam_yaw, label="SLAM", color="blue", lw=1.5)
    for l_idx, lt in enumerate(d["lap_times"], start=1):
        ax_y.axvline(lt, color="red", linestyle="--", alpha=0.6)
        ax_y.text(lt, ax_y.get_ylim()[1]*0.85 if row>0 else 0.5, f"К{l_idx}", color="red", fontsize=9, ha="center")
    ax_y.set_ylabel("Ошибка Yaw, рад", fontsize=11)
    ax_y.set_title(f"{label}: Ошибка угла", fontsize=12, fontweight="bold")
    ax_y.grid(True, linestyle=":", alpha=0.6)
    ax_y.legend(loc="upper left")

axes[3, 0].set_xlabel("Время симуляции, с", fontsize=11)
axes[3, 1].set_xlabel("Время симуляции, с", fontsize=11)

plt.tight_layout()
error_plots_path = os.path.join(results_dir, "errors_comparison.png")
plt.savefig(error_plots_path, dpi=200)
plt.close()
print("Saved errors plot to:", error_plots_path)

# 2. Графики траекторий на плоскости XY
fig, axes = plt.subplots(1, 4, figsize=(20, 5))
for idx, (name, label) in enumerate(zip(exp_names, exp_labels)):
    ax = axes[idx]
    d = data[name]
    ax.plot(d["gt"][:, 0], d["gt"][:, 1], "k-", lw=2, label="Ground Truth")
    ax.plot(d["odom"][:, 0], d["odom"][:, 1], "orange", linestyle="--", lw=1.5, label="Одометрия")
    ax.plot(d["slam"][:, 0], d["slam"][:, 1], "b-", alpha=0.7, lw=1.5, label="SLAM")
    ax.plot(0, -1.25, "ro", markersize=7, label="Старт (0, -1.25)")
    ax.set_title(label, fontsize=11, fontweight="bold")
    ax.set_xlabel("X, м")
    if idx == 0:
        ax.set_ylabel("Y, м")
        ax.legend(loc="upper right")
    ax.axis("equal")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.set_xlim(-2.5, 2.5)
    ax.set_ylim(-2.5, 2.5)

plt.tight_layout()
traj_plots_path = os.path.join(results_dir, "trajectories_comparison.png")
plt.savefig(traj_plots_path, dpi=200)
plt.close()
print("Saved trajectories plot to:", traj_plots_path)

# 3. Сравнение карт
fig, axes = plt.subplots(1, 5, figsize=(25, 5))
# Reference
axes[0].imshow(ref_arr, cmap="gray", extent=[ref_origin_x, ref_origin_x + ref_arr.shape[1]*ref_res, ref_origin_y, ref_origin_y + ref_arr.shape[0]*ref_res], origin="lower")
axes[0].set_title("Эталонная карта", fontsize=12, fontweight="bold")
axes[0].set_xlim(-3.1, 3.1)
axes[0].set_ylim(-3.1, 3.1)
axes[0].grid(True, linestyle=":", alpha=0.5)

for idx, (name, label) in enumerate(zip(exp_names, exp_labels), start=1):
    ax = axes[idx]
    grid = map_metrics[name]["slam_grid"]
    # -1 unknown -> 128 (gray), 0 free -> 255 (white), 100 occupied -> 0 (black)
    disp = np.full(grid.shape, 128, dtype=np.uint8)
    disp[grid == 0] = 255
    disp[grid > 50] = 0
    ax.imshow(disp, cmap="gray", extent=[eval_min_x, eval_max_x, eval_min_y, eval_max_y], origin="lower")
    cov = map_metrics[name]["coverage"] * 100
    iou = map_metrics[name]["iou"] * 100
    ax.set_title(f"{label}\nCov: {cov:.1f}% | IoU: {iou:.2f}%", fontsize=11, fontweight="bold")
    ax.set_xlim(-3.1, 3.1)
    ax.set_ylim(-3.1, 3.1)
    ax.grid(True, linestyle=":", alpha=0.5)

plt.tight_layout()
maps_plots_path = os.path.join(results_dir, "maps_comparison.png")
plt.savefig(maps_plots_path, dpi=200)
plt.close()
print("Saved maps plot to:", maps_plots_path)

