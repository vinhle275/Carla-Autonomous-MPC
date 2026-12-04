"""Interactive CARLA 2D map pickers and 3D preview helpers for Process 0."""

import glob
import math
import os
import subprocess
import sys
import numpy as np

_carla_module = None
_carla_connection_cache = {}
_road_network_cache = {}


def _import_carla():
    """Lazy-import carla Python API, appending known .egg locations if needed."""
    global _carla_module
    if _carla_module is not None:
        return _carla_module

    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
    py_tag = f"{sys.version_info.major}.{sys.version_info.minor}"
    arch_tag = "win-amd64" if os.name == "nt" else "linux-x86_64"

    search_dirs = [
        os.path.join(repo_root, "carla/dist"),
        os.path.join(repo_root, "../PythonAPI/carla/dist"),
        "/mnt/d/Appfile/Carla/CARLA_0.9.15/WindowsNoEditor/PythonAPI/carla/dist",
        "D:/Appfile/Carla/CARLA_0.9.15/WindowsNoEditor/PythonAPI/carla/dist",
    ]
    for base_dir in search_dirs:
        patterns = [
            os.path.join(base_dir, f"carla-*{py_tag}-{arch_tag}.egg"),
            os.path.join(base_dir, "carla-*.egg"),
        ]
        for pattern in patterns:
            for egg in glob.glob(pattern):
                if egg not in sys.path:
                    sys.path.append(egg)

    try:
        import carla  # type: ignore
    except ImportError as exc:
        raise ImportError(
            "Không tìm thấy thư viện Python 'carla'. Hãy kích hoạt đúng conda env "
            "(ví dụ: conda activate carla_env) hoặc kiểm tra CARLA PythonAPI .egg."
        ) from exc

    _carla_module = carla
    return _carla_module


def detect_default_carla_host() -> str:
    """
    Tự động phát hiện địa chỉ CARLA Server mặc định:
    - Ubuntu Linux thuần / Windows: '127.0.0.1'
    - WSL2: IP host Windows lấy qua `ip route show default` hoặc `/etc/resolv.conf`
    """
    try:
        if os.path.exists("/proc/version"):
            with open("/proc/version", "r", encoding="utf-8", errors="ignore") as f:
                if "microsoft" in f.read().lower():
                    try:
                        out = subprocess.check_output(
                            ["ip", "route", "show", "default"],
                            stderr=subprocess.DEVNULL,
                            text=True,
                            timeout=2.0,
                        )
                        for line in out.splitlines():
                            parts = line.split()
                            if len(parts) >= 3:
                                return parts[2]
                    except Exception:
                        pass

                    if os.path.exists("/etc/resolv.conf"):
                        with open("/etc/resolv.conf", "r", encoding="utf-8", errors="ignore") as rf:
                            for line in rf:
                                line = line.strip()
                                if line.startswith("nameserver"):
                                    parts = line.split()
                                    if len(parts) >= 2:
                                        return parts[1]
    except Exception:
        pass

    return "127.0.0.1"


def connect_carla(host=None, port=2000, timeout=10.0):
    """Kết nối và cache (client, world, carla_map, connected_host) theo (host, port)."""
    cache_key = (host or "__auto__", int(port))
    if cache_key in _carla_connection_cache:
        return _carla_connection_cache[cache_key]

    carla = _import_carla()
    primary_host = host if host else detect_default_carla_host()
    hosts_to_try = []
    for candidate in (primary_host, "127.0.0.1", "localhost"):
        if candidate and candidate not in hosts_to_try:
            hosts_to_try.append(candidate)

    last_err = None
    for h in hosts_to_try:
        try:
            print(f"[CARLA] Đang kết nối CARLA Server tại {h}:{port}...")
            client = carla.Client(h, int(port))
            client.set_timeout(float(timeout))
            world = client.get_world()
            carla_map = world.get_map()
            print(f"[CARLA] Kết nối thành công tới {h}:{port} (Map: {carla_map.name})!")
            conn = (client, world, carla_map, h)
            _carla_connection_cache[cache_key] = conn
            return conn
        except Exception as exc:
            last_err = exc
            continue

    raise ConnectionError(
        f"Không thể kết nối đến CARLA Server tại {hosts_to_try} cổng {port}. "
        f"Hãy đảm bảo bạn đã chạy CARLA Server (ví dụ: DRI_PRIME=1 ./CarlaUE4.sh -quality-level=Low). "
        f"Chi tiết: {last_err}"
    )


def get_carla_road_network(host=None, port=2000):
    """Trích xuất và cache mạng lưới tâm đường 2D (carla_y_arr, carla_x_arr)."""
    cache_key = (host or "__auto__", int(port))
    if cache_key in _road_network_cache:
        return _road_network_cache[cache_key]

    _, _, carla_map, _ = connect_carla(host=host, port=port)
    print("[CARLA] Đang trích xuất dữ liệu bản đồ 2D (Tâm các làn đường)...")
    waypoints = carla_map.generate_waypoints(distance=2.0)
    carla_y_arr = np.array([w.transform.location.y for w in waypoints], dtype=float)
    carla_x_arr = np.array([w.transform.location.x for w in waypoints], dtype=float)

    _road_network_cache[cache_key] = (carla_y_arr, carla_x_arr)
    return _road_network_cache[cache_key]


class PathAnchorPicker:
    """CỬA SỔ 1: Chọn các điểm neo đường đi (Snap tự động vào tâm đường ô xám)."""

    def __init__(self, carla_y_data, carla_x_data):
        import matplotlib.pyplot as plt

        self._plt = plt
        self.clicked_points = []
        self.carla_y_data = np.asarray(carla_y_data, dtype=float)
        self.carla_x_data = np.asarray(carla_x_data, dtype=float)

        self.fig, self.ax = plt.subplots(figsize=(11, 8.5))
        self.ax.scatter(
            self.carla_y_data,
            self.carla_x_data,
            s=1.5,
            c="lightgray",
            label="Road Network (Bản đồ đường)",
        )
        self.ax.set_title(
            "BƯỚC 1: CHỌN ĐƯỜNG ĐI (Chuột Trái = Chọn/Snap | Chuột Phải = Undo | ENTER = Chốt | ESC = Hủy)",
            fontsize=10.5,
            fontweight="bold",
            color="darkgreen",
        )
        self.ax.set_xlabel("Trục Ngang (CARLA Y)")
        self.ax.set_ylabel("Trục Dọc (CARLA X)")
        self.ax.axis("equal")
        self.ax.grid(True, linestyle="--", alpha=0.6)

        self.path_line, = self.ax.plot(
            [], [], "go-", markersize=6, linewidth=2.0, label="Đường xe đi (Path Anchors)"
        )
        self.ax.legend(loc="upper right")

        self.fig.canvas.mpl_connect("button_press_event", self.on_click)
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)

    def on_click(self, event):
        if event.inaxes != self.ax or self.fig.canvas.toolbar.mode != "":
            return
        if len(self.carla_y_data) == 0:
            return

        click_y, click_x = event.xdata, event.ydata

        if event.button == 1:
            dists = np.hypot(self.carla_y_data - click_y, self.carla_x_data - click_x)
            idx = int(np.argmin(dists))
            closest_y = float(self.carla_y_data[idx])
            closest_x = float(self.carla_x_data[idx])

            if self.clicked_points and self.clicked_points[-1] == (closest_y, closest_x):
                return
            self.clicked_points.append((closest_y, closest_x))
            self.update_plot()
            print(
                f"  [+] Điểm neo #{len(self.clicked_points)} (snap): "
                f"(x={closest_x:.2f}, y={closest_y:.2f})"
            )

        elif event.button == 3:
            if self.clicked_points:
                removed = self.clicked_points.pop()
                self.update_plot()
                print(f"  [-] Undo điểm neo tại (x={removed[1]:.2f}, y={removed[0]:.2f})")

    def on_key(self, event):
        if event.key == "enter":
            if len(self.clicked_points) < 2:
                print("[CẢNH BÁO] Cần chọn ít nhất 2 điểm trước khi chốt đường đi!")
                return
            self._plt.close(self.fig)
        elif event.key == "escape":
            self.clicked_points = []
            print("[HỦY] Đã hủy chọn đường đi bằng phím ESC.")
            self._plt.close(self.fig)

    def update_plot(self):
        if self.clicked_points:
            ys, xs = zip(*self.clicked_points)
            self.path_line.set_data(ys, xs)
        else:
            self.path_line.set_data([], [])
        self.fig.canvas.draw_idle()

    def get_anchors(self):
        self._plt.show()
        x_anchors = [round(float(pt[1]), 2) for pt in self.clicked_points]
        y_anchors = [round(float(pt[0]), 2) for pt in self.clicked_points]
        return x_anchors, y_anchors


class ObstaclePicker:
    """CỬA SỔ 2: Hiển thị quỹ đạo PCHIP mượt và click đặt vật cản cố định."""

    def __init__(self, carla_y_data, carla_x_data, x_traj, y_traj, theta_traj=None, obstacle_size=0.5):
        import matplotlib.pyplot as plt

        self._plt = plt
        self.carla_y_data = carla_y_data
        self.carla_x_data = carla_x_data
        self.x_traj = x_traj
        self.y_traj = y_traj
        self.theta_traj = theta_traj
        self.obstacle_size = float(obstacle_size)
        self.clicked_obstacles = []

        self.fig, self.ax = plt.subplots(figsize=(11, 8.5))
        self.ax.scatter(carla_y_data, carla_x_data, s=1.5, c="lightgray", label="Road Network")
        self.ax.plot(y_traj, x_traj, "g-", linewidth=2.5, label="Quỹ đạo xe chạy (PCHIP Reference)")

        self.ax.scatter(
            [y_traj[0]],
            [x_traj[0]],
            s=120,
            c="blue",
            marker="o",
            edgecolors="black",
            linewidth=1.5,
            label=f"Điểm bắt đầu (Start: {x_traj[0]:.1f}, {y_traj[0]:.1f})",
            zorder=5,
        )

        step = max(len(x_traj) // 15, 1)
        for i in range(0, len(x_traj) - step // 2, step):
            dy = y_traj[i + step // 2] - y_traj[i]
            dx = x_traj[i + step // 2] - x_traj[i]
            self.ax.arrow(
                y_traj[i],
                x_traj[i],
                dy * 0.7,
                dx * 0.7,
                head_width=1.0,
                head_length=1.5,
                fc="darkgreen",
                ec="darkgreen",
                zorder=4,
            )

        self.obstacle_scatter = self.ax.scatter(
            [],
            [],
            s=100,
            c="red",
            marker="s",
            edgecolors="black",
            linewidth=1.5,
            label=f"Vật cản ({self.obstacle_size:.2f}x{self.obstacle_size:.2f}m)",
            zorder=6,
        )

        self.ax.set_title(
            "BƯỚC 2: CHỌN VẬT CẢN TĨNH (Chuột Trái = Đặt vật cản Đỏ | Chuột Phải = Undo | ENTER = Hoàn tất)",
            fontsize=10.5,
            fontweight="bold",
            color="darkred",
        )
        self.ax.set_xlabel("Trục Ngang (CARLA Y)")
        self.ax.set_ylabel("Trục Dọc (CARLA X)")
        self.ax.axis("equal")
        self.ax.grid(True, linestyle="--", alpha=0.6)
        self.ax.legend(loc="upper right")

        self.fig.canvas.mpl_connect("button_press_event", self.on_click)
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)

    def on_click(self, event):
        if event.inaxes != self.ax or self.fig.canvas.toolbar.mode != "":
            return

        click_y, click_x = event.xdata, event.ydata

        if event.button == 1:
            self.clicked_obstacles.append((click_y, click_x))
            self.update_plot()
            print(
                f"  [+] Vật cản tĩnh #{len(self.clicked_obstacles)} tại CARLA Pos: "
                f"(x={click_x:.2f}, y={click_y:.2f})"
            )

        elif event.button == 3:
            if self.clicked_obstacles:
                removed = self.clicked_obstacles.pop()
                self.update_plot()
                print(f"  [-] Đã xóa vật cản tĩnh gần nhất tại (x={removed[1]:.2f}, y={removed[0]:.2f})")

    def on_key(self, event):
        if event.key == "enter":
            self._plt.close(self.fig)

    def update_plot(self):
        if self.clicked_obstacles:
            oys, oxs = zip(*self.clicked_obstacles)
            self.obstacle_scatter.set_offsets(list(zip(oys, oxs)))
        else:
            self.obstacle_scatter.set_offsets(np.empty((0, 2)))
        self.fig.canvas.draw_idle()

    def get_obstacles(self):
        self._plt.show()
        return [
            {
                "x": round(float(pt[1]), 2),
                "y": round(float(pt[0]), 2),
                "size": self.obstacle_size,
            }
            for pt in self.clicked_obstacles
        ]


class MovingObstaclePicker:
    """
    CỬA SỔ 3: Hiển thị quỹ đạo PCHIP và vật cản tĩnh, cho phép vẽ đường đi vật cản di động.
    """

    _COLOR_CYCLE = [
        "orange",
        "purple",
        "cyan",
        "magenta",
        "brown",
        "lime",
        "gold",
        "salmon",
    ]

    def __init__(
        self,
        carla_y_data,
        carla_x_data,
        x_traj,
        y_traj,
        static_obstacles=None,
        moving_speed_ms=9.0,
    ):
        import matplotlib.pyplot as plt

        self._plt = plt
        self.carla_y_data = carla_y_data
        self.carla_x_data = carla_x_data
        self.x_traj = x_traj
        self.y_traj = y_traj
        self.static_obstacles = static_obstacles or []
        self.moving_speed_ms = float(moving_speed_ms)

        self.moving_obstacles = []
        self._current_wps = []

        self.fig, self.ax = plt.subplots(figsize=(13, 9))
        self.ax.scatter(
            carla_y_data, carla_x_data, s=1.5, c="lightgray", label="Road Network", zorder=1
        )
        self.ax.plot(
            y_traj, x_traj, "g-", linewidth=2.5, label="Quỹ đạo xe ego (PCHIP)", zorder=2
        )
        self.ax.scatter(
            [y_traj[0]],
            [x_traj[0]],
            s=120,
            c="blue",
            marker="o",
            edgecolors="black",
            linewidth=1.5,
            zorder=5,
            label=f"Start ego ({x_traj[0]:.1f}, {y_traj[0]:.1f})",
        )

        if self.static_obstacles:
            ox = [o["x"] for o in self.static_obstacles]
            oy = [o["y"] for o in self.static_obstacles]
            self.ax.scatter(
                oy,
                ox,
                s=100,
                c="red",
                marker="s",
                edgecolors="black",
                linewidth=1.5,
                zorder=6,
                label="Vật cản cố định",
            )

        self._current_line, = self.ax.plot(
            [],
            [],
            "o--",
            color="darkorange",
            markersize=7,
            linewidth=2.0,
            label="Vật cản đang vẽ (chưa chốt)",
            zorder=7,
        )

        title = (
            "BƯỚC 3: VẼ ĐƯỜNG ĐI VẬT CẢN DI ĐỘNG\n"
            "(Chuột Trái = Thêm WP | N = Chốt & vẽ xe mới | Chuột Phải = Xóa WP | ENTER = Hoàn tất)"
        )
        self.ax.set_title(title, fontsize=10, fontweight="bold", color="darkorange")
        self.ax.set_xlabel("Trục Ngang (CARLA Y)")
        self.ax.set_ylabel("Trục Dọc (CARLA X)")
        self.ax.axis("equal")
        self.ax.grid(True, linestyle="--", alpha=0.6)
        self.ax.legend(loc="upper right", fontsize=8)

        self.fig.canvas.mpl_connect("button_press_event", self.on_click)
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)

    def _refresh_current_line(self):
        if self._current_wps:
            ys = [p[0] for p in self._current_wps]
            xs = [p[1] for p in self._current_wps]
            self._current_line.set_data(ys, xs)
        else:
            self._current_line.set_data([], [])
        self.fig.canvas.draw_idle()

    def _finish_current_obstacle(self):
        """Chốt vật cản đang vẽ, lưu lại và vẽ lên lớp màu khác."""
        if len(self._current_wps) < 2:
            print("[CẢNH BÁO] Cần ít nhất 2 waypoint để chốt vật cản di động!")
            return False

        idx = len(self.moving_obstacles)
        color = self._COLOR_CYCLE[idx % len(self._COLOR_CYCLE)]
        ys = [p[0] for p in self._current_wps]
        xs = [p[1] for p in self._current_wps]

        self.ax.plot(
            ys,
            xs,
            "o-",
            color=color,
            markersize=7,
            linewidth=2.5,
            zorder=7,
            label=f"Vật cản #{idx + 1} ({self.moving_speed_ms:.1f} m/s)",
        )
        self.ax.scatter(
            [ys[0]],
            [xs[0]],
            s=180,
            marker="*",
            color=color,
            edgecolors="black",
            linewidth=1.2,
            zorder=8,
        )
        self.ax.annotate(
            f"START #{idx + 1}",
            xy=(ys[0], xs[0]),
            fontsize=8,
            color=color,
            xytext=(5, 5),
            textcoords="offset points",
        )

        wps_converted = [
            {"x": round(float(p[1]), 2), "y": round(float(p[0]), 2)} for p in self._current_wps
        ]
        self.moving_obstacles.append(
            {
                "id": idx + 1,
                "waypoints": wps_converted,
                "speed_ms": self.moving_speed_ms,
            }
        )

        self._current_wps = []
        self._current_line.set_data([], [])
        self.ax.legend(loc="upper right", fontsize=8)
        self.fig.canvas.draw_idle()

        print(
            f"[CHỐT] Vật cản di động #{idx + 1} đã lưu "
            f"({len(wps_converted)} waypoints, v = {self.moving_speed_ms:.1f} m/s)"
        )
        return True

    def on_click(self, event):
        if event.inaxes != self.ax or self.fig.canvas.toolbar.mode != "":
            return

        click_y, click_x = event.xdata, event.ydata

        if event.button == 1:
            self._current_wps.append((click_y, click_x))
            self._refresh_current_line()
            print(
                f"  [WP] Vật cản đang vẽ: waypoint #{len(self._current_wps)} "
                f"tại (x={click_x:.2f}, y={click_y:.2f})"
            )

        elif event.button == 3:
            if self._current_wps:
                removed = self._current_wps.pop()
                self._refresh_current_line()
                print(f"  [-] Đã xóa waypoint tại (x={removed[1]:.2f}, y={removed[0]:.2f})")

    def on_key(self, event):
        if event.key in ("n", "N"):
            self._finish_current_obstacle()
        elif event.key == "enter":
            if len(self._current_wps) >= 2:
                self._finish_current_obstacle()
            elif self._current_wps:
                print(
                    f"[CẢNH BÁO] Vật cản hiện tại chỉ có {len(self._current_wps)} waypoint, "
                    "cần ít nhất 2. Bỏ qua."
                )
            self._plt.close(self.fig)

    def get_moving_obstacles(self):
        self._plt.show()
        return self.moving_obstacles


def get_path_anchors(host=None, port=2000):
    """BƯỚC 1: Mở Cửa sổ 1 chọn các điểm neo đường đi."""
    carla_y_data, carla_x_data = get_carla_road_network(host=host, port=port)

    print("\n================ [BƯỚC 1: CHỌN ĐƯỜNG ĐI TRÊN BẢN ĐỒ 2D] ================")
    print("  - Click chuột trái : Chọn các điểm xe sẽ đi (tự snap vào tâm đường ô xám).")
    print("  - Click chuột phải : Xóa điểm vừa chọn (Undo).")
    print("  - Nhấn ENTER       : Chốt đường đi -> nội suy PCHIP và sang Bước 2.")
    print("  - Nhấn ESC         : Hủy thao tác.")
    print("========================================================================\n")

    picker = PathAnchorPicker(carla_y_data, carla_x_data)
    return picker.get_anchors()


def pick_obstacles_on_trajectory(
    x_traj, y_traj, theta_traj=None, host=None, port=2000, obstacle_size=0.5
):
    """BƯỚC 2: Mở Cửa sổ 2 chọn các vật cản tĩnh."""
    carla_y_data, carla_x_data = get_carla_road_network(host=host, port=port)

    print("\n================ [BƯỚC 2: CHỌN VẬT CẢN TĨNH TRÊN QUỸ ĐẠO] ================")
    print("  - Quỹ đạo PCHIP mượt mà (màu xanh lá) đã được hiển thị trên bản đồ.")
    print("  - Click chuột trái : Đặt vật cản tĩnh màu đỏ tại vị trí click.")
    print("  - Click chuột phải : Xóa vật cản vừa đặt (Undo).")
    print("  - Nhấn ENTER       : Chốt danh sách vật cản tĩnh -> sang Bước 3.")
    print("=========================================================================\n")

    picker = ObstaclePicker(
        carla_y_data,
        carla_x_data,
        x_traj,
        y_traj,
        theta_traj=theta_traj,
        obstacle_size=obstacle_size,
    )
    return picker.get_obstacles()


def pick_moving_obstacles_on_trajectory(
    x_traj, y_traj, static_obstacles=None, host=None, port=2000, moving_speed_ms=9.0
):
    """BƯỚC 3: Mở Cửa sổ 3 vẽ đường đi của các vật cản di động."""
    carla_y_data, carla_x_data = get_carla_road_network(host=host, port=port)

    print("\n================ [BƯỚC 3: VẼ ĐƯỜNG ĐI VẬT CẢN DI ĐỘNG] ================")
    print(f"  - Vật cản di động chạy với tốc độ = {moving_speed_ms:.1f} m/s ({moving_speed_ms * 3.6:.1f} km/h).")
    print("  - Click chuột trái : Thêm waypoint cho vật cản đang vẽ.")
    print("  - Click chuột phải : Xóa waypoint cuối (Undo).")
    print("  - Phim N           : Chốt vật cản hiện tại và bắt đầu vẽ vật cản mới.")
    print("  - Phim ENTER       : Hoàn tất và lưu CSV (nhấn ngay để bỏ qua nếu không có).")
    print("=========================================================================\n")

    picker = MovingObstaclePicker(
        carla_y_data,
        carla_x_data,
        x_traj,
        y_traj,
        static_obstacles=static_obstacles,
        moving_speed_ms=moving_speed_ms,
    )
    return picker.get_moving_obstacles()


def preview_scenario_3d(
    x_traj,
    y_traj,
    theta_traj,
    obstacles,
    moving_obstacles,
    obstacle_size=0.5,
    life_time=20.0,
    host=None,
    port=2000,
):
    """BƯỚC 4 (Tùy chọn): Vẽ preview quỹ đạo và vật cản 3D lên bản đồ CARLA."""
    if not x_traj:
        return

    carla = _import_carla()
    _, world, carla_map, _ = connect_carla(host=host, port=port)
    debug = world.debug

    # Di chuyển spectator lên trên điểm xuất phát
    yaw_deg = math.degrees(theta_traj[0]) if theta_traj else 0.0
    spectator = world.get_spectator()
    spectator.set_transform(
        carla.Transform(
            carla.Location(x=float(x_traj[0]), y=float(y_traj[0]), z=35.0),
            carla.Rotation(pitch=-75.0, yaw=float(yaw_deg), roll=0.0),
        )
    )

    # Vẽ quỹ đạo xanh lá + mũi tên đỏ chỉ hướng (subsample an toàn để không spam debug)
    stride = max(1, len(x_traj) // 600)
    last_z = 0.5
    drawn_idx = 0
    for i in range(0, len(x_traj), stride):
        x_c, y_c = float(x_traj[i]), float(y_traj[i])
        wp = carla_map.get_waypoint(
            carla.Location(x=x_c, y=y_c, z=0.0),
            project_to_road=True,
            lane_type=carla.LaneType.Any,
        )
        z_c = wp.transform.location.z + 0.3 if wp else last_z
        last_z = z_c

        loc = carla.Location(x=x_c, y=y_c, z=z_c)
        debug.draw_point(
            loc, size=0.10, color=carla.Color(0, 255, 0), life_time=float(life_time)
        )
        if theta_traj is not None and drawn_idx % 10 == 0:
            th = float(theta_traj[i])
            end_loc = carla.Location(
                x=x_c + 1.2 * math.cos(th), y=y_c + 1.2 * math.sin(th), z=z_c
            )
            debug.draw_arrow(
                loc,
                end_loc,
                thickness=0.05,
                arrow_size=0.15,
                color=carla.Color(255, 0, 0),
                life_time=float(life_time),
            )
        drawn_idx += 1

    # Vẽ khối hộp 3D vật cản tĩnh màu đỏ
    for obs in obstacles:
        ox, oy = float(obs["x"]), float(obs["y"])
        sz = float(obs.get("size", obstacle_size))
        wp = carla_map.get_waypoint(
            carla.Location(x=ox, y=oy, z=0.0),
            project_to_road=True,
            lane_type=carla.LaneType.Any,
        )
        oz = wp.transform.location.z + sz / 2.0 if wp else 0.5
        box = carla.BoundingBox(
            carla.Location(x=ox, y=oy, z=oz),
            carla.Vector3D(x=sz / 2.0, y=sz / 2.0, z=sz / 2.0),
        )
        debug.draw_box(
            box,
            carla.Rotation(0, 0, 0),
            thickness=0.1,
            color=carla.Color(255, 0, 0),
            life_time=float(life_time),
        )
        debug.draw_string(
            carla.Location(x=ox, y=oy, z=oz + sz),
            "OBS",
            draw_shadow=True,
            color=carla.Color(255, 80, 80),
            life_time=float(life_time),
        )

    # Vẽ đường đi vật cản di động màu cam
    for mov in moving_obstacles:
        wps = mov.get("waypoints", [])
        mov_id = mov.get("id", 0)
        if not wps:
            continue
        for i in range(len(wps) - 1):
            x1, y1 = float(wps[i]["x"]), float(wps[i]["y"])
            x2, y2 = float(wps[i + 1]["x"]), float(wps[i + 1]["y"])
            wp1 = carla_map.get_waypoint(
                carla.Location(x=x1, y=y1, z=0.0),
                project_to_road=True,
                lane_type=carla.LaneType.Any,
            )
            wp2 = carla_map.get_waypoint(
                carla.Location(x=x2, y=y2, z=0.0),
                project_to_road=True,
                lane_type=carla.LaneType.Any,
            )
            z1 = wp1.transform.location.z + 0.35 if wp1 else 0.5
            z2 = wp2.transform.location.z + 0.35 if wp2 else 0.5
            debug.draw_line(
                carla.Location(x=x1, y=y1, z=z1),
                carla.Location(x=x2, y=y2, z=z2),
                thickness=0.12,
                color=carla.Color(255, 165, 0),
                life_time=float(life_time),
            )
        sx, sy = float(wps[0]["x"]), float(wps[0]["y"])
        wp0 = carla_map.get_waypoint(
            carla.Location(x=sx, y=sy, z=0.0),
            project_to_road=True,
            lane_type=carla.LaneType.Any,
        )
        sz0 = wp0.transform.location.z + 1.0 if wp0 else 1.0
        debug.draw_string(
            carla.Location(x=sx, y=sy, z=sz0),
            f"MOV#{mov_id}",
            draw_shadow=True,
            color=carla.Color(255, 180, 0),
            life_time=float(life_time),
        )
