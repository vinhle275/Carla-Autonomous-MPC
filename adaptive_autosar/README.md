# Adaptive AUTOSAR (R25-11) Integration — Trajectory Tracking MPC on CARLA 0.9.15

Thư mục này chứa toàn bộ phần tích hợp bộ điều khiển bám quỹ đạo **Linearized QP-MPC** (C++20) lên nền tảng **PopcornSAR PAIO/PARA (AUTOSAR Adaptive Platform R25-11)**, giao tiếp vòng lặp kín **20 Hz (50 ms)** với **CARLA Simulator 0.9.15** qua giao thức **SOME/IP & Service Discovery**.

## 1. Cấu trúc thư mục
- `paio_model/`: Bộ tệp thiết kế mô hình `.arxml` xuất từ PopcornSAR PAIO (Service Interfaces `4096`, `4097`, `4098`, Port Mapping, Manifest cho mô phỏng và đích `RPi5_HPC`).
- `CM/`, `EM/`, `cmake/`, `generated-files.json`: Mã nguồn và cấu hình Communication / Execution Management sinh từ PARA.
- `MpcControllerAppType_Process/`: Ứng dụng Adaptive Application C++20 (`StubMpcController` Adapter đồng bộ đa luồng qua `std::mutex` + vòng lặp 20 Hz).
- `carla_bridge/carla_someip_bridge.py`: Cầu nối External ECU, phản hồi SOME/IP-SD, truyền trạng thái xe, vật cản, hành lang OpenDRIVE (20 Hz) và xuất telemetry CSV.
- `docker/`: Kịch bản khởi chạy `para-exec.sh`, cấu hình runtime `para_etc/` và script triển khai.
- `docs/`: Tài liệu kiến trúc & bàn giao kỹ thuật (`adaptive_autosar_mpc_handover.html`) và dữ liệu thực nghiệm (`para_simulation_telemetry.csv`).

> **Lưu ý liên kết mã nguồn:** Thư mục này dùng chung lõi thuật toán tại `../libs/`, bộ giải `../third_party/osqp/` và dữ liệu quỹ đạo tại `../configs/trajectories/` ở thư mục gốc repository.

## 2. Chuẩn bị môi trường (Ubuntu & Windows)

### Bước 2.1 — Tải Docker Image PARA từ PopcornSAR
1. Truy cập trang **Download** của PopcornSAR và đăng nhập bằng **email trường (`@hcmut.edu.vn`)** đã được cấp quyền truy cập.
2. Tại thẻ **PARA** (*Docker — AUTOSAR Adaptive Platform Functional Clusters*), giữ mặc định phiên bản **`26.10 (Latest)`** với gói **`PARA_vECU_26.10.30_x64`** (522.6 MB), sau đó bấm nút **`Copy`**.
3. Dán lệnh vừa sao chép vào Terminal để Docker kéo image về máy, rồi kiểm tra tên image + tag bằng `docker images` (thay vào `<TEN_PARA_IMAGE>` ở bước sau).

### Bước 2.2 — Khởi tạo Container & Cài Python 3.10 cho CARLA
Clone nhánh `adaptive-autosar-c++` về máy và khởi chạy container:

```bash
git clone -b adaptive-autosar-c++ [https://github.com/vinhle275/Carla-Autonomous-MPC.git](https://github.com/vinhle275/Carla-Autonomous-MPC.git)
cd Carla-Autonomous-MPC
docker run -dit --name para_mpc_sim --add-host=host.docker.internal:host-gateway -v "${PWD}:/workspace/Carla-Autonomous-MPC" <TEN_PARA_IMAGE> bash
```

Cài môi trường ảo **Python 3.10** tại `/opt/carla_venv` bằng `uv` (`carla==0.9.15` không hỗ trợ Python 3.12 mặc định trên Ubuntu 24.04):

```bash
docker exec -it para_mpc_sim bash -c "ln -sfn /workspace/Carla-Autonomous-MPC /workspace/mpc_upstream && apt-get update && apt-get install -y curl ca-certificates && curl -LsSf [https://astral.sh/uv/install.sh](https://astral.sh/uv/install.sh) | sh && /root/.local/bin/uv venv --python 3.10 /opt/carla_venv && /root/.local/bin/uv pip install --python /opt/carla_venv/bin/python carla==0.9.15 numpy"
```

## 3. Biên dịch & Nạp cấu hình ứng dụng C++20 (Build trên Docker)

```bash
docker exec -it -w /workspace/Carla-Autonomous-MPC/adaptive_autosar para_mpc_sim bash -c "rm -rf build && mkdir build && cd build && cmake .. -DCMAKE_PREFIX_PATH=/opt/para_run && make -j4 && cp MpcControllerAppType_Process/src/MpcControllerAppType /opt/para_run/bin/ && cp -r ../docker/para_etc/* /opt/para_run/etc/"
```

## 4. Quy trình chạy mô phỏng khép kín (20 Hz)

1. **Khởi chạy CARLA Simulator 0.9.15 trên máy Host:**
   - **Ubuntu:** `./CarlaUE4.sh -windowed -ResX=1280 -ResY=720 -fps=20 -quality-level=Low`
   - **Windows PowerShell:** `.\CarlaUE4.exe -windowed -ResX=1280 -ResY=720 -fps=20 -dx11 -prefernvidia`
2. **Terminal 1 — Khởi chạy PARA Adaptive AUTOSAR Runtime:**
   ```bash
   docker exec -it -w /opt/para_run para_mpc_sim bash -c "/opt/para_run/para-exec.sh"
   ```
3. **Terminal 2 — Khởi chạy CARLA SOME/IP Bridge:**
   ```bash
   docker exec -it -w /workspace para_mpc_sim /opt/carla_venv/bin/python /workspace/Carla-Autonomous-MPC/adaptive_autosar/carla_bridge/carla_someip_bridge.py
   ```
4. **Kết thúc & đồng bộ kết quả:** Nhấn `Ctrl + C` ở Terminal 2 trước, Terminal 1 sau. Tệp `para_simulation_telemetry.csv` tự động lưu đồng thời tại `/workspace/` và `/workspace/Carla-Autonomous-MPC/`:
   - **Container tạo mới có cờ `-v` (như Bước 2.2):** File tự động xuất hiện ngay tại thư mục gốc `Carla-Autonomous-MPC/` trên máy Host.
   - **Container có sẵn trước đó (không gắn cờ `-v` mount):** Chạy thêm `docker cp <CONTAINER_ID>:/workspace/para_simulation_telemetry.csv ./para_simulation_telemetry.csv` để lấy file ra máy Host.

> **Dấu hiệu chạy chuẩn:** Terminal 1 báo `motion=1 perc=1`, `solve_ms` ổn định **0.6 – 2.8 ms**, xe tự động né vật cản (`BYPASS_PHẢI` / `BYPASS_TRÁI`), dừng chờ xe cắt ngang (`ROADBLOCK_STOP`) và dừng hẳn tại đích `(-51.95, 117.96)`. Xem chi tiết kiến trúc tại `docs/adaptive_autosar_mpc_handover.html`.
