#!/usr/bin/env bash
# ==============================================================================
# DOCKER ENTRYPOINT: AUTOSAR ADAPTIVE MULTI-PROCESS EXECUTION MANAGER
# Điều phối 3 tiến trình C++ độc lập + Bridge Server bên trong Docker
# ==============================================================================

set -e

# Xóa Shared Memory cũ
rm -f /dev/shm/av_ara_* 2>/dev/null || true

# Tự động dò tìm IP CARLA host (WSL2 lấy Windows Host IP, Linux native mặc định 127.0.0.1)
DEFAULT_HOST="127.0.0.1"
if [ -n "$CARLA_HOST" ]; then
    DEFAULT_HOST="$CARLA_HOST"
elif grep -qi microsoft /proc/version 2>/dev/null; then
    WSL_HOST=""
    if command -v ip >/dev/null 2>&1; then
        WSL_HOST=$(ip route show default 2>/dev/null | awk '{print $3}')
    fi
    if [ -z "$WSL_HOST" ] && [ -f /etc/resolv.conf ]; then
        WSL_HOST=$(grep nameserver /etc/resolv.conf | awk '{print $2}')
    fi
    if [ -n "$WSL_HOST" ]; then
        DEFAULT_HOST="$WSL_HOST"
    fi
fi

CARLA_HOST="$DEFAULT_HOST"
VIEWER_FLAG="--viewer"
OBS_FLAG="--with-obstacles"
TRAJ_PATH="/app/configs/trajectories/reference_trajectory.csv"
OBS_PATH=""
MOBS_PATH=""

# Đọc các tham số dòng lệnh truyền từ docker run
while [[ $# -gt 0 ]]; do
    case "$1" in
        --host)
            CARLA_HOST="$2"
            shift 2
            ;;
        --viewer)
            VIEWER_FLAG="--viewer"
            shift
            ;;
        --no-viewer)
            VIEWER_FLAG="--no-viewer"
            shift
            ;;
        --with-obstacles)
            OBS_FLAG="--with-obstacles"
            shift
            ;;
        --no-obstacles)
            OBS_FLAG="--no-obstacles"
            shift
            ;;
        --traj)
            TRAJ_PATH="$2"
            shift 2
            ;;
        --obs)
            OBS_PATH="$2"
            shift 2
            ;;
        --moving-obs)
            MOBS_PATH="$2"
            shift 2
            ;;
        *)
            shift
            ;;
    esac
done

echo "===================================================================="
echo "  AUTOSAR AP MULTI-PROCESS RUNTIME (INSIDE DOCKER CONTAINER)        "
echo "===================================================================="
echo "[DOCKER EM] CARLA Host:  $CARLA_HOST"
echo "[DOCKER EM] Viewer mode: $VIEWER_FLAG | Obstacles: $OBS_FLAG"
echo "[DOCKER EM] Trajectory:  $TRAJ_PATH"

PID_BRIDGE=""
PID_P1=""
PID_P2=""
PID_P3=""

cleanup() {
    echo ""
    echo "[DOCKER EM] Dừng tất cả tiến trình AUTOSAR trong container..."
    [ -n "$PID_P3" ] && kill -TERM "$PID_P3" 2>/dev/null || true
    [ -n "$PID_P2" ] && kill -TERM "$PID_P2" 2>/dev/null || true
    [ -n "$PID_P1" ] && kill -TERM "$PID_P1" 2>/dev/null || true
    [ -n "$PID_BRIDGE" ] && kill -TERM "$PID_BRIDGE" 2>/dev/null || true
    sleep 0.3
    [ -n "$PID_P3" ] && kill -9 "$PID_P3" 2>/dev/null || true
    [ -n "$PID_P2" ] && kill -9 "$PID_P2" 2>/dev/null || true
    [ -n "$PID_P1" ] && kill -9 "$PID_P1" 2>/dev/null || true
    [ -n "$PID_BRIDGE" ] && kill -9 "$PID_BRIDGE" 2>/dev/null || true
    rm -f /dev/shm/av_ara_* 2>/dev/null || true
    echo "[DOCKER EM] Container đã hoàn tất dọn dẹp và thoát an toàn."
}
trap cleanup EXIT INT TERM

# 1. Khởi chạy CARLA Bridge Server (Python Adapter)
echo "[START] Khởi chạy CARLA Bridge Server..."
BRIDGE_ARGS=(--host "$CARLA_HOST" "$OBS_FLAG" "$VIEWER_FLAG" --traj "$TRAJ_PATH")
[ -n "$OBS_PATH" ] && BRIDGE_ARGS+=(--obs "$OBS_PATH")
[ -n "$MOBS_PATH" ] && BRIDGE_ARGS+=(--moving-obs "$MOBS_PATH")

python3 /app/tools/carla_bridge/carla_bridge_server.py "${BRIDGE_ARGS[@]}" &
PID_BRIDGE=$!

# 2. Chờ Bridge mở cổng 20050
echo -n "[DOCKER EM] Đang chờ CARLA Bridge khởi tạo"
BRIDGE_READY=0
for i in {1..30}; do
    sleep 1
    echo -n "."
    if ss -lnt 2>/dev/null | grep -q ':20050'; then
        BRIDGE_READY=1
        break
    fi
    if ! kill -0 "$PID_BRIDGE" 2>/dev/null; then
        echo " [ERROR] CARLA Bridge đã thoát bất ngờ!"
        exit 1
    fi
done
if [ "$BRIDGE_READY" -eq 0 ]; then
    echo " [ERROR] Timeout chờ CARLA Bridge mở cổng 20050!"
    exit 1
fi
echo " [OK]"
sleep 1

# 3. Khởi chạy Process 1: PAIO Vehicle Interface (100Hz - ASIL-D)
echo "[START] Khởi chạy Process 1: PAIO Vehicle Interface (100Hz)..."
/app/paio_vehicle_interface 127.0.0.1 20050 &
PID_P1=$!
sleep 1

# 4. Khởi chạy Process 2: Autonomous Core (50Hz - ASIL-B/D)
echo "[START] Khởi chạy Process 2: Autonomous Core MPC (50Hz)..."
/app/autonomous_core "$TRAJ_PATH" &
PID_P2=$!
sleep 1

# 5. Khởi chạy Process 3: HMI Diagnostics (20Hz - QM)
echo "[START] Khởi chạy Process 3: HMI Diagnostics (20Hz)..."
echo "===================================================================="
/app/hmi_diagnostics /app/simulation_telemetry.csv &
PID_P3=$!

# 6. Giám sát: Khi Process 2 về đích HOẶC người dùng đóng cửa sổ Viewer, đóng container ngay
while kill -0 "$PID_P2" 2>/dev/null && kill -0 "$PID_BRIDGE" 2>/dev/null; do
    sleep 0.1
done

exit 0
