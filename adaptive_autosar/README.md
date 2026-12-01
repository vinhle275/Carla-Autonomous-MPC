# Trajectory Tracking MPC on Adaptive AUTOSAR (R25-11) & CARLA 0.9.15

Tích hợp bộ điều khiển bám quỹ đạo **Linearized QP-MPC** (C++20) lên nền tảng **PopcornSAR PAIO/PARA (AUTOSAR Adaptive Platform R25-11)**, giao tiếp vòng lặp kín **20 Hz (50 ms)** với **CARLA Simulator 0.9.15** qua giao thức **SOME/IP & Service Discovery**.

## Cấu trúc thư mục
- `paio_model/`: Tệp mô hình thiết kế `.arxml` xuất từ PopcornSAR PAIO.
- `CM/`, `EM/`, `cmake/`, `generated-files.json`: Mã nguồn và manifest cấu hình Communication & Execution Management sinh từ PARA.
- `MpcControllerAppType_Process/`: Ứng dụng Adaptive Application C++20 (`StubMpcController` Adapter + vòng lặp điều khiển 20 Hz).
- `mpc_upstream/`: Thư viện lõi thuật toán QP-MPC, phát hiện vật cản Frenet OBB, rào chắn an toàn vạch vàng và dữ liệu quỹ đạo/vật cản.
- `carla_bridge/carla_someip_bridge.py`: Cầu nối SOME/IP-SD (UDP Big-Endian) đồng bộ trạng thái xe, vật cản, hành lang OpenDRIVE và xuất telemetry CSV.
- `docker/`: Kịch bản khởi chạy `para-exec.sh`, cấu hình runtime `para_etc/` và script triển khai.
- `docs/`: Tài liệu kiến trúc bàn giao (PDF/HTML) và dữ liệu thực nghiệm `para_simulation_telemetry.csv`.

## Quy trình chạy vòng lặp kín 20 Hz
1. **Khởi chạy CARLA Simulator (Windows):** `CarlaUE4.exe -windowed -ResX=1280 -ResY=720 -fps=20 -dx11 -prefernvidia`
2. **Khởi chạy PARA Runtime (Docker Tab 1):** `docker exec -it -w /opt/para_run 0fbdcda6a7d1 bash -c "/opt/para_run/para-exec.sh"`
3. **Khởi chạy CARLA SOME/IP Bridge (Docker Tab 2):** `docker exec -it -w /workspace 0fbdcda6a7d1 /opt/carla_venv/bin/python /workspace/carla_someip_bridge.py`
