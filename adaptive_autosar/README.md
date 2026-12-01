# Adaptive AUTOSAR (R25-11) Integration — Trajectory Tracking MPC on CARLA 0.9.15

Thư mục này chứa toàn bộ phần tích hợp bộ điều khiển bám quỹ đạo **Linearized QP-MPC** (C++20) lên nền tảng **PopcornSAR PAIO/PARA (AUTOSAR Adaptive Platform R25-11)**, giao tiếp vòng lặp kín **20 Hz (50 ms)** với **CARLA Simulator 0.9.15** qua giao thức **SOME/IP & Service Discovery**.

## 1. Cấu trúc thư mục

- `paio_model/`: Bộ tệp thiết kế mô hình `.arxml` xuất từ PopcornSAR PAIO (Service Interfaces `4096`, `4097`, `4098`, Port Mapping, Manifest cho cả môi trường mô phỏng và đích `RPi5_HPC`).
- `CM/`, `EM/`, `cmake/`, `generated-files.json`: Mã nguồn và cấu hình Communication Management / Execution Management sinh từ bộ công cụ PARA.
- `MpcControllerAppType_Process/`: Mã nguồn ứng dụng Adaptive Application C++20 (`StubMpcController` Adapter đồng bộ đa luồng qua `std::mutex` + vòng lặp điều khiển 20 Hz).
- `carla_bridge/carla_someip_bridge.py`: Cầu nối đóng vai trò External ECU, tự động phản hồi SOME/IP-SD, truyền trạng thái xe, vật cản, hành lang OpenDRIVE (20 Hz) và xuất telemetry CSV.
- `docker/`: Kịch bản khởi chạy `para-exec.sh`, cấu hình runtime `para_etc/` và script triển khai.
- `docs/`: Tài liệu thiết kế kiến trúc & bàn giao kỹ thuật (`adaptive_autosar_mpc_handover.html`) và dữ liệu thực nghiệm mẫu (`para_simulation_telemetry.csv`).

> **Lưu ý liên kết mã nguồn:** Thư mục này dùng chung lõi thuật toán tại `../libs/`, bộ giải `../third_party/osqp/` và dữ liệu quỹ đạo tại `../configs/trajectories/` ở thư mục gốc repository.

---

## 2. Chuẩn bị môi trường (Ubuntu & Windows)

### Yêu cầu phần mềm
1. **CARLA Simulator 0.9.15** cài đặt trên máy host (Ubuntu hoặc Windows).
2. **Docker Image chứa PopcornSAR PARA R25-11 Runtime** (`/opt/para_run`) và môi trường Python (`/opt/carla_venv` đã cài `carla==0.9.15`, `numpy`). *(Liên hệ Nhi để nhận file `.tar` xuất từ `docker save` nếu máy chưa có sẵn image PARA)*.

### Khởi tạo Container & Ánh xạ đường dẫn
Clone nhánh `adaptive-autosar-c++` về máy và khởi chạy container có mount thư mục repository vào `/workspace/Carla-Autonomous-MPC` (trên Ubuntu thêm cờ `--add-host=host.docker.internal:host-gateway` để cầu nối tự nhận diện CARLA trên máy host mà không cần sửa code):

```bash
git clone -b adaptive-autosar-c++ [https://github.com/vinhle275/Carla-Autonomous-MPC.git](https://github.com/vinhle275/Carla-Autonomous-MPC.git)
cd Carla-Autonomous-MPC

docker run -dit --name para_mpc_sim --add-host=host.docker.internal:host-gateway -v "$(pwd):/workspace/Carla-Autonomous-MPC" <TEN_PARA_IMAGE>
```

Tạo liên kết mềm bên trong container để lõi C++ và Python Bridge tự động nạp đúng thư mục `configs/trajectories/`:

```bash
docker exec -it para_mpc_sim ln -sfn /workspace/Carla-Autonomous-MPC /workspace/mpc_upstream
```

---

## 3. Biên dịch ứng dụng C++20 (Build trên Docker)

Thực hiện bước này khi chạy lần đầu hoặc sau khi chỉnh sửa thuật toán trong `libs/` / `MpcControllerAppType_Process/`:

```bash
docker exec -it -w /workspace/Carla-Autonomous-MPC/adaptive_autosar para_mpc_sim bash -c "
  mkdir -p build && cd build &&
  cmake .. -DCMAKE_PREFIX_PATH=/opt/para_run &&
  make -j\$(nproc) &&
  cp MpcControllerAppType_Process/src/MpcControllerAppType_Process /opt/para_run/bin/
"
```

---

## 4. Quy trình chạy mô phỏng khép kín (20 Hz)

### Bước 1 — Khởi chạy CARLA Simulator trên máy Host
- **Trên Ubuntu:**
  ```bash
  ./CarlaUE4.sh -windowed -ResX=1280 -ResY=720 -fps=20
  ```
- **Trên Windows (khóa DirectX 11 & GPU rời):**
  ```powershell
  CarlaUE4.exe -windowed -ResX=1280 -ResY=720 -fps=20 -dx11 -prefernvidia
  ```

### Bước 2 — Terminal 1: Khởi chạy PARA Adaptive AUTOSAR Runtime
```bash
docker exec -it -w /opt/para_run para_mpc_sim bash -c "/opt/para_run/para-exec.sh"
```

### Bước 3 — Terminal 2: Khởi chạy CARLA SOME/IP Bridge
```bash
docker exec -it -w /workspace para_mpc_sim /opt/carla_venv/bin/python /workspace/Carla-Autonomous-MPC/adaptive_autosar/carla_bridge/carla_someip_bridge.py
```

### Dấu hiệu hệ thống hoạt động chuẩn
- **Terminal 1 (PARA):** In thông báo đã tìm thấy và đăng ký đủ 4 sự kiện (`ServiceId=4096` và `4098`), trạng thái `motion=1 perc=1`, thời gian giải QP-MPC `solve_ms` ổn định trong khoảng **0.6 – 2.8 ms** (< 50 ms), tự động né vượt các vật cản (`BYPASS_PHẢI` / `BYPASS_TRÁI`), dừng chờ xe cắt ngang (`ROADBLOCK_STOP`) và phanh dừng hẳn tại đích `(-51.95, 117.96)`.
- **Terminal 2 (Bridge):** Hiển thị vị trí xe Ego cập nhật liên tục ở 20 Hz; khi nhấn `Ctrl + C` kết thúc phiên chạy (dừng Terminal 2 trước, Terminal 1 sau), dữ liệu được tự động lưu tại `/workspace/para_simulation_telemetry.csv`.

---

## 5. Xuất dữ liệu Telemetry & Tài liệu chi tiết

- **Lấy file CSV kết quả ra máy host để vẽ biểu đồ đối chiếu với `simulation_telemetry.csv`:**
  ```bash
  docker cp para_mpc_sim:/workspace/para_simulation_telemetry.csv ./para_simulation_telemetry.csv
  ```
- **Tài liệu kiến trúc & giải thích luồng dữ liệu chi tiết:** Mở tệp `docs/adaptive_autosar_mpc_handover.html` trực tiếp trên trình duyệt web.
