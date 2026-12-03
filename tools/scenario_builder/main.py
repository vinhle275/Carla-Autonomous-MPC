#!/usr/bin/env python3
"""
==============================================================================
PROCESS 0: scenario_builder (Offline Scenario & Trajectory Setup GUI)
- Bước 1: Click điểm neo trên bản đồ CARLA 2D để nội suy quỹ đạo PCHIP
- Bước 2: Click đặt vật cản tĩnh (obstacles.csv)
- Bước 3: Vẽ đường đi vật cản di động (moving_obstacles.csv)
- Bước 4: (Tùy chọn) Preview 3D trên CARLA Server
==============================================================================
"""

import argparse
import csv
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from map_pickers import (
    detect_default_carla_host,
    get_path_anchors,
    pick_moving_obstacles_on_trajectory,
    pick_obstacles_on_trajectory,
    preview_scenario_3d,
)
from spline_gen import generate_trajectory

BASE_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "../.."))
DEFAULT_OUT_DIR = os.path.join(BASE_DIR, "configs/trajectories")
TRAJECTORY_CSV_PATH = os.path.join(DEFAULT_OUT_DIR, "reference_trajectory.csv")
OBSTACLES_CSV_PATH = os.path.join(DEFAULT_OUT_DIR, "obstacles.csv")
MOVING_OBSTACLES_CSV_PATH = os.path.join(DEFAULT_OUT_DIR, "moving_obstacles.csv")


def save_waypoints_to_csv(waypoints, filename=TRAJECTORY_CSV_PATH):
    """Ghi danh sách waypoint quỹ đạo ra file CSV chuẩn C++ TrajectoryLoader."""
    os.makedirs(os.path.dirname(os.path.abspath(filename)), exist_ok=True)
    with open(filename, mode="w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["x", "y", "theta_rad", "v_m_s"])
        for wp in waypoints:
            writer.writerow(
                [round(wp[0], 4), round(wp[1], 4), round(wp[2], 4), round(wp[3], 4)]
            )
    print(f"\n[THÀNH CÔNG] Đã lưu {len(waypoints)} waypoints vào: {filename}")


def save_obstacles_to_csv(obstacles, filename=OBSTACLES_CSV_PATH, default_size=0.5):
    """Ghi danh sách vật cản tĩnh (x, y, size) ra file CSV."""
    os.makedirs(os.path.dirname(os.path.abspath(filename)), exist_ok=True)
    with open(filename, mode="w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["x", "y", "size"])
        for obs in obstacles:
            size = float(obs.get("size", default_size))
            writer.writerow([round(obs["x"], 4), round(obs["y"], 4), round(size, 4)])
    print(f"[THÀNH CÔNG] Đã lưu {len(obstacles)} vật cản tĩnh vào: {filename}")


def save_moving_obstacles_to_csv(
    moving_obstacles, filename=MOVING_OBSTACLES_CSV_PATH, trigger_dist_m=0.0
):
    """
    Ghi danh sách vật cản di động ra file CSV.
    - Mặc định (5 cột): obstacle_id,wp_index,x,y,speed_ms
    - Nếu có trigger_dist_m > 0: thêm cột thứ 6 trigger_dist_m
    """
    os.makedirs(os.path.dirname(os.path.abspath(filename)), exist_ok=True)
    use_trigger_col = float(trigger_dist_m) > 0.0 or any(
        float(obs.get("trigger_dist_m", 0.0)) > 0.0 for obs in moving_obstacles
    )

    with open(filename, mode="w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        if use_trigger_col:
            writer.writerow(
                ["obstacle_id", "wp_index", "x", "y", "speed_ms", "trigger_dist_m"]
            )
        else:
            writer.writerow(["obstacle_id", "wp_index", "x", "y", "speed_ms"])

        for obs in moving_obstacles:
            obs_id = obs["id"]
            speed = float(obs["speed_ms"])
            trig = float(obs.get("trigger_dist_m", trigger_dist_m))
            for wp_idx, wp in enumerate(obs["waypoints"]):
                row = [
                    obs_id,
                    wp_idx,
                    round(wp["x"], 4),
                    round(wp["y"], 4),
                    round(speed, 4),
                ]
                if use_trigger_col:
                    row.append(round(trig, 4))
                writer.writerow(row)

    total_wps = sum(len(o["waypoints"]) for o in moving_obstacles)
    print(
        f"[THÀNH CÔNG] Đã lưu {len(moving_obstacles)} vật cản di động "
        f"({total_wps} waypoints) vào: {filename}"
    )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Process 0 (scenario_builder): Tạo quỹ đạo tham chiếu & kịch bản vật cản cho CARLA MPC C++20"
    )
    parser.add_argument(
        "--host",
        type=str,
        default=None,
        help="Địa chỉ CARLA Server (mặc định tự nhận: 127.0.0.1 trên Linux, gateway trên WSL2)",
    )
    parser.add_argument("--port", type=int, default=2000, help="Cổng CARLA Server (mặc định: 2000)")
    parser.add_argument(
        "--out-dir",
        type=str,
        default=DEFAULT_OUT_DIR,
        help=f"Thư mục lưu 3 file CSV đầu ra (mặc định: {DEFAULT_OUT_DIR})",
    )
    parser.add_argument("--speed", type=float, default=10.0, help="Vận tốc tối đa tham chiếu v_max [m/s] (mặc định: 10.0)")
    parser.add_argument(
        "--a-lat-max",
        type=float,
        default=3.0,
        help="Gia tốc ngang tối đa khi vào cua [m/s^2] (mặc định: 3.0)",
    )
    parser.add_argument("--ds", type=float, default=0.1, help="Khoảng cách lấy mẫu waypoint [m] (mặc định: 0.1)")
    parser.add_argument(
        "--obstacle-size",
        type=float,
        default=0.5,
        help="Kích thước cạnh vật cản tĩnh [m] (mặc định: 0.5)",
    )
    parser.add_argument(
        "--moving-speed",
        type=float,
        default=9.0,
        help="Vận tốc vật cản di động [m/s] (mặc định: 9.0)",
    )
    parser.add_argument(
        "--trigger-dist",
        type=float,
        default=0.0,
        help="Khoảng cách kích hoạt vật cản di động [m] (>0 sẽ ghi thêm cột trigger_dist_m)",
    )
    parser.add_argument(
        "--skip-obstacles",
        action="store_true",
        help="Bỏ qua Bước 2 (xuất obstacles.csv rỗng)",
    )
    parser.add_argument(
        "--skip-moving",
        action="store_true",
        help="Bỏ qua Bước 3 (xuất moving_obstacles.csv rỗng)",
    )
    parser.add_argument(
        "--no-preview",
        action="store_true",
        help="Tắt Bước 4 preview 3D trên CARLA Server",
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    carla_host = args.host if args.host else detect_default_carla_host()
    out_dir = os.path.abspath(args.out_dir)

    traj_path = os.path.join(out_dir, "reference_trajectory.csv")
    obs_path = os.path.join(out_dir, "obstacles.csv")
    mobs_path = os.path.join(out_dir, "moving_obstacles.csv")

    print("==========================================================")
    print("   PROCESS 0: scenario_builder (GUI Tool Tiền kỳ)        ")
    print("==========================================================")
    print(f"CARLA Host : {carla_host}:{args.port}")
    print(f"Output Dir : {out_dir}")
    print(f"v_max      : {args.speed:.1f} m/s | ds = {args.ds:.2f} m | a_lat_max = {args.a_lat_max:.1f} m/s^2")
    print(f"Moving spd : {args.moving_speed:.1f} m/s | Obstacle size = {args.obstacle_size:.2f} m")

    # Bước 1: Chọn các điểm neo đường đi
    x_anchors, y_anchors = get_path_anchors(host=carla_host, port=args.port)
    if not x_anchors or len(x_anchors) < 2:
        print("[HỦY] Bạn chưa chọn đủ ít nhất 2 điểm neo. Giữ nguyên các file CSV cũ.")
        return 1

    # Nội suy quỹ đạo PCHIP mượt
    print(f"\n--- ĐANG NỘI SUY QUỸ ĐẠO PCHIP (V_MAX = {args.speed:.1f} m/s) ---")
    trajectory = generate_trajectory(
        x_anchors, y_anchors, ds=args.ds, v_max=args.speed, a_lat_max=args.a_lat_max
    )
    x_traj = [wp[0] for wp in trajectory]
    y_traj = [wp[1] for wp in trajectory]
    theta_traj = [wp[2] for wp in trajectory]

    # Bước 2: Chọn vật cản tĩnh
    if args.skip_obstacles:
        obstacles = []
        print("\n[THÔNG BÁO] Đã bỏ qua Bước 2 (--skip-obstacles).")
    else:
        obstacles = pick_obstacles_on_trajectory(
            x_traj,
            y_traj,
            theta_traj=theta_traj,
            host=carla_host,
            port=args.port,
            obstacle_size=args.obstacle_size,
        )

    # Bước 3: Vẽ đường đi vật cản di động
    if args.skip_moving:
        moving_obstacles = []
        print("\n[THÔNG BÁO] Đã bỏ qua Bước 3 (--skip-moving).")
    else:
        moving_obstacles = pick_moving_obstacles_on_trajectory(
            x_traj,
            y_traj,
            static_obstacles=obstacles,
            host=carla_host,
            port=args.port,
            moving_speed_ms=args.moving_speed,
        )

    # Ghi 3 file CSV đầu ra
    save_waypoints_to_csv(trajectory, traj_path)
    save_obstacles_to_csv(obstacles, obs_path, default_size=args.obstacle_size)
    save_moving_obstacles_to_csv(
        moving_obstacles, mobs_path, trigger_dist_m=args.trigger_dist
    )
    if not moving_obstacles:
        print("[THÔNG BÁO] Không có vật cản di động nào được chọn (moving_obstacles.csv rỗng).")

    # Xóa cache hành lang OpenDRIVE cũ nếu có để bridge tạo lại theo quỹ đạo mới
    stale_cache = os.path.join(out_dir, "opendrive_corridor_cache.csv")
    if os.path.exists(stale_cache):
        try:
            os.remove(stale_cache)
            print(f"[DỌN DẸP] Đã xóa cache hành lang cũ: {stale_cache}")
        except OSError as exc:
            print(f"[CẢNH BÁO] Không thể xóa {stale_cache}: {exc}")

    # Bước 4: Preview 3D trên CARLA Server
    if not args.no_preview:
        print("\n--- BƯỚC 4: HIỂN THỊ PREVIEW 3D TRÊN CARLA ---")
        try:
            preview_scenario_3d(
                x_traj,
                y_traj,
                theta_traj,
                obstacles,
                moving_obstacles,
                obstacle_size=args.obstacle_size,
                life_time=20.0,
                host=carla_host,
                port=args.port,
            )
            print(
                f"[HOÀN THÀNH] Đã vẽ preview 3D ({len(trajectory)} waypoints, "
                f"{len(obstacles)} vật cản tĩnh, {len(moving_obstacles)} vật cản di động) "
                "lên CARLA trong 20s!"
            )
        except Exception as exc:
            print(f"[CẢNH BÁO] Không thể vẽ preview 3D trên CARLA ({exc}). Các file CSV đã được lưu an toàn.")

    # In lệnh chạy mô phỏng tương ứng
    print("\n--- LỆNH CHẠY MÔ PHỎNG AUTOSAR C++20 ---")
    if os.path.normpath(out_dir) == os.path.normpath(DEFAULT_OUT_DIR):
        print("./launch_multiprocess.sh")
    else:
        rel_traj = os.path.relpath(traj_path, BASE_DIR)
        rel_obs = os.path.relpath(obs_path, BASE_DIR)
        rel_mobs = os.path.relpath(mobs_path, BASE_DIR)
        print(
            f'./launch_multiprocess.sh --traj "{rel_traj}" --obs "{rel_obs}" --moving-obs "{rel_mobs}"'
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
