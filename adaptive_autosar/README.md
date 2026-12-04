# Adaptive AUTOSAR (R25-11) Integration — Trajectory Tracking MPC on CARLA 0.9.15

Thư mục này chứa phần tích hợp bộ điều khiển bám quỹ đạo **Linearized QP-MPC** (C++20) lên nền tảng **PopcornSAR PAIO/PARA (AUTOSAR Adaptive Platform R25-11)**, giao tiếp vòng lặp kín **20 Hz (50 ms)** (hỗ trợ tham số hóa tần số lên tới 50–100 Hz) với **CARLA Simulator 0.9.15** qua giao thức **SOME/IP & Service Discovery**.

## 1. Cấu trúc thư mục
- `paio_model/`: Bộ tệp thiết kế mô hình `.arxml` xuất từ PopcornSAR PAIO (Service Interfaces `4096`, `4097`, `4098`, Port Mapping, Manifest cho mô phỏng và đích `RPi5_HPC`).
- `CM/`, `EM/`, `cmake/`, `generated-files.json`: Mã nguồn và cấu hình Communication / Execution Management sinh từ PARA.
- `MpcControllerAppType_Process/`: Ứng dụng Adaptive Application C++20 (`StubMpcController` Adapter snapshot mutex ngắn + Watchdog timeout `200 ms` + làm mượt anti-jerk + `detect_from_rgb_image(nullptr,...)` qua tầng EMA).
- `carla_bridge/carla_someip_bridge.py`: Cầu nối External ECU chạy trên **Host** (hỗ trợ cửa sổ **Pygame Cockpit `--viewer`**, chọn kịch bản **`--tc <01..10>`**, Watchdog Fail-Safe `200 ms`, cấu hình IP qua `--bind-ip` / `--ecu-ip`, xuất telemetry CSV vào `adaptive_autosar/runtime/`).
- `docker/`: Kịch bản khởi chạy `para-exec.sh`, cấu hình runtime `para_etc/` và helper đổi IP mạng `configure_para_net.sh`.
- `docs/`: Tài liệu kiến trúc & bàn giao kỹ thuật (`adaptive_autosar_mpc_handover.html`) và dữ liệu mẫu (`para_simulation_telemetry.csv`).

> **Lưu ý liên kết mã nguồn:** Thư mục này dùng chung lõi thuật toán tại `../libs/`, bộ giải `../third_party/osqp/` và bộ kịch bản tại `../testcase/01..10/` ở thư mục gốc repository.

## 2. Chuẩn bị môi trường Ubuntu (2-ECU: Host Cockpit ↔ Container PARA)

### Bước 2.1 — Kéo Docker Image PARA từ PopcornSAR
1. Đăng nhập trang **Download** của PopcornSAR bằng **email trường (`@hcmut.edu.vn`)**.
2. Chọn **PARA** → **`26.10 (Latest)`** → **`PARA_vECU_26.10.30_x64`**, chạy lệnh `docker login` và `docker pull` được cấp.

### Bước 2.2 — Tạo mạng Docker tĩnh & khởi chạy container `para_mpc_sim`
```bash
docker network create --subnet=192.168.65.0/24 para_net

docker run -dit --name para_mpc_sim \
  --network para_net --ip 192.168.65.6 \
  --add-host=host.docker.internal:host-gateway \
  -v "/home/tam-phuc/carla_simulator/Carla-Autonomous-MPC:/workspace/Carla-Autonomous-MPC" \
  pars.popcornsar.com/para-trial/para-r2511-rs:PARA_vECU_26.10.30_x64
```
*(Nếu chạy trên Windows Docker Desktop có sẵn IP `192.168.65.6` hoặc triển khai lên Raspberry Pi 5 LAN, xem mục `configure_para_net.sh` bên dưới.)*

### Bước 2.3 — Biên dịch & nạp cấu hình `MpcControllerAppType` trong container
```bash
docker exec -it -w /workspace/Carla-Autonomous-MPC/adaptive_autosar para_mpc_sim bash -c '
  rm -rf build && mkdir build && cd build &&
  cmake .. -DPARA_SDK=/opt/para-sdk &&
  make -j"$(nproc)" &&
  mkdir -p /opt/para-sdk/etc /opt/para-sdk/var \
           /opt/para-sdk/opt/MpcControllerAppType_Process/bin \
           /opt/para-sdk/opt/MpcControllerAppType_Process/etc &&
  cp MpcControllerAppType_Process/src/MpcControllerAppType /opt/para-sdk/opt/MpcControllerAppType_Process/bin/ &&
  cp -r ../MpcControllerAppType_Process/manifest/* /opt/para-sdk/opt/MpcControllerAppType_Process/etc/ &&
  cp -r ../docker/para_etc/* /opt/para-sdk/etc/ &&
  cp ../docker/para-exec.sh /opt/para-sdk/para-exec.sh && chmod +x /opt/para-sdk/para-exec.sh
'
```
*(Nếu cần chạy bridge ngay bên trong container không dùng Host, cài Python 3.10 bằng `uv`: `curl -LsSf https://astral.sh/uv/install.sh | sh`.)*

## 3. Chạy mô phỏng khép kín (Host Cockpit ↔ PARA ECU)

1. **Terminal 1 — Khởi chạy CARLA Simulator 0.9.15 trên Host Ubuntu:**
   ```bash
   ./CarlaUE4.sh -windowed -ResX=1280 -ResY=720 -fps=20 -quality-level=Low
   ```
2. **Terminal 2 — Khởi chạy PARA Adaptive AUTOSAR Runtime (Container ECU `192.168.65.6`):**
   ```bash
   docker exec -it -w /opt/para-sdk para_mpc_sim /opt/para-sdk/para-exec.sh
   ```
3. **Terminal 3 — Khởi chạy CARLA SOME/IP Bridge + Cockpit Viewer (trên Host Ubuntu):**
   ```bash
   conda activate carla_env
   python Carla-Autonomous-MPC/adaptive_autosar/carla_bridge/carla_someip_bridge.py \
     --tc 10 --viewer --bind-ip 192.168.65.1 --ecu-ip 192.168.65.6
   ```
   - Đổi kịch bản test bằng `--tc 01` đến `--tc 10` (mặc định `--tc 10` = tuyến demo 370 m).
   - Chạy không cửa sổ Pygame bằng `--no-viewer`; tự thoát khi về đích bằng `--auto-exit`.
   - File cache hành lang & telemetry CSV lưu tự động tại `adaptive_autosar/runtime/`.
   - Nếu bật `ufw` trên Ubuntu, mở UDP giữa Bridge (`192.168.65.1`) và `para_net`:
     ```bash
     sudo ufw allow in on br-$(docker network inspect para_net -f '{{.Id}}' | cut -c1-12)
     ```

4. **Kiểm thử Fault-Injection Watchdog (200 ms):**
   Khi xe đang chạy, mở terminal khác chạy:
   ```bash
   docker exec para_mpc_sim pkill -9 MpcControllerAppType
   ```
   Cửa sổ Cockpit lập tức chuyển sang `WATCHDOG FAIL-SAFE: MẤT KẾT NỐI ECU`, Bridge ép `brake = 1.0`, `throttle = 0.0` và giữ nguyên `last_valid_steer`.

## 4. Đổi IP cho mạng LAN 2-ECU thật (Raspberry Pi 5)
- **SOME/IP-SD Multicast:** toàn bộ ARXML, `para_etc` và `carla_someip_bridge.py` dùng chung `224.244.224.245:30490`.
- Trên ECU chạy PARA (hoặc trong container), đổi IP nhanh mà không sửa tay từng JSON:
  ```bash
  ./docker/configure_para_net.sh 192.168.10.2 224.244.224.245 /opt/para-sdk/etc
  ```
- Trên PC chạy CARLA Bridge:
  ```bash
  python carla_someip_bridge.py --bind-ip 192.168.10.1 --ecu-ip 192.168.10.2 --tc 10
  ```
