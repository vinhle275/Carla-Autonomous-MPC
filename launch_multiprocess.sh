#!/usr/bin/env bash
# ==============================================================================
# AUTONOMOUS VEHICLE MPC - AUTOSAR ADAPTIVE MULTI-PROCESS EXECUTION MANAGER
# Khởi chạy độc lập 3 Process ASIL riêng biệt giao tiếp qua POSIX Shared Memory
# ==============================================================================

set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Nối cpp_mpc_env/bin vào CUỐI PATH để tìm cmake mà không ghi đè python3 của carla_env
if [ -d "$HOME/miniconda3/envs/cpp_mpc_env/bin" ]; then
    export PATH="$PATH:$HOME/miniconda3/envs/cpp_mpc_env/bin"
fi

# Dọn dẹp triệt để các tiến trình cũ còn sót lại từ lần chạy trước
pkill -9 -f "autonomous_core" 2>/dev/null || true
pkill -9 -f "paio_vehicle_interface" 2>/dev/null || true
pkill -9 -f "hmi_diagnostics" 2>/dev/null || true
pkill -9 -f "carla_bridge_server.py" 2>/dev/null || true
rm -f /dev/shm/av_ara_* 2>/dev/null || true

# Tự động phát hiện IP host Windows nếu chạy từ bên trong WSL2
DEFAULT_HOST="127.0.0.1"
if grep -qi microsoft /proc/version 2>/dev/null; then
    WSL_HOST=$(ip route show default 2>/dev/null | awk '{print $3}')
    if [ -z "$WSL_HOST" ] && [ -f "/etc/resolv.conf" ]; then
        WSL_HOST=$(grep nameserver /etc/resolv.conf | awk '{print $2}')
    fi
    if [ -n "$WSL_HOST" ]; then
        DEFAULT_HOST="$WSL_HOST"
    fi
fi

# Tự động tìm Python có cài sẵn carla, numpy, pygame
PYTHON_BIN=""
if command -v python3 >/dev/null 2>&1 && python3 -c "import carla, numpy, pygame" >/dev/null 2>&1; then
    PYTHON_BIN="$(command -v python3)"
else
    for cand in \
        "$HOME/miniconda3/envs/carla_env/bin/python3" \
        "$HOME/anaconda3/envs/carla_env/bin/python3" \
        "venv/bin/python3" \
        "../venv/bin/python3"; do
        if [ -x "$cand" ] && "$cand" -c "import carla, numpy, pygame" >/dev/null 2>&1; then
            PYTHON_BIN="$cand"
            break
        fi
    done
fi
if [ -z "$PYTHON_BIN" ]; then
    PYTHON_BIN="python3"
fi

# Nhận diện tham số dòng lệnh
CARLA_HOST="$DEFAULT_HOST"
VIEWER_FLAG="--viewer"
OBS_FLAG="--with-obstacles"
TC_MODE=""
TC_ID=""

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
        --tc-all)
            TC_MODE="all"
            shift
            ;;
        --tc-*)
            TC_MODE="single"
            TC_ID="${1#--tc-}"
            shift
            ;;
        *)
            shift
            ;;
    esac
done

echo "===================================================================="
echo "    AUTOSAR ADAPTIVE PLATFORM RUNTIME (MULTI-PROCESS ARCHITECTURE)  "
echo "===================================================================="
echo "[INFO] CARLA Host:  $CARLA_HOST"
echo "[INFO] Python Bin:  $PYTHON_BIN"
echo "[INFO] Viewer mode: $VIEWER_FLAG | Obstacles: $OBS_FLAG"

# 1. Biên dịch incremental đảm bảo mã mới nhất
if [ ! -f "build_linux/Makefile" ] && [ ! -f "build_linux/build.ninja" ]; then
    mkdir -p build_linux
    cmake -B build_linux -DCMAKE_BUILD_TYPE=Release
fi
cmake --build build_linux -j4 --target paio_vehicle_interface autonomous_core hmi_diagnostics

# Biến lưu trữ PID của các tiến trình
PID_BRIDGE=""
PID_P1=""
PID_P2=""
PID_P3=""

cleanup() {
    echo ""
    echo "[AUTOSAR EM] Đang dừng tất cả các tiến trình (Fail-Safe Shutdown)..."
    [ -n "$PID_P3" ] && kill -TERM "$PID_P3" 2>/dev/null || true
    [ -n "$PID_P2" ] && kill -TERM "$PID_P2" 2>/dev/null || true
    [ -n "$PID_P1" ] && kill -TERM "$PID_P1" 2>/dev/null || true
    [ -n "$PID_BRIDGE" ] && kill -TERM "$PID_BRIDGE" 2>/dev/null || true
    sleep 0.3
    [ -n "$PID_P3" ] && kill -9 "$PID_P3" 2>/dev/null || true
    [ -n "$PID_P2" ] && kill -9 "$PID_P2" 2>/dev/null || true
    [ -n "$PID_P1" ] && kill -9 "$PID_P1" 2>/dev/null || true
    [ -n "$PID_BRIDGE" ] && kill -9 "$PID_BRIDGE" 2>/dev/null || true
    pkill -9 -f "autonomous_core" 2>/dev/null || true
    pkill -9 -f "paio_vehicle_interface" 2>/dev/null || true
    pkill -9 -f "hmi_diagnostics" 2>/dev/null || true
    pkill -9 -f "carla_bridge_server.py" 2>/dev/null || true
    rm -f /dev/shm/av_ara_* 2>/dev/null || true
    echo "[AUTOSAR EM] Toàn bộ hệ thống AUTOSAR đã dừng hoàn tất và an toàn."
}
trap cleanup EXIT INT TERM

run_single_case() {
    local TRAJ_PATH="$1"
    local OBS_PATH="$2"
    local MOBS_PATH="$3"

    echo "[INFO] Trajectory:  $TRAJ_PATH"
    [ -n "$OBS_PATH" ] && echo "[INFO] Obstacles:   $OBS_PATH"
    [ -n "$MOBS_PATH" ] && echo "[INFO] Moving Obs:  $MOBS_PATH"

    # 2. Khởi chạy Cầu nối CARLA Bridge (Python Adapter)
    echo "[START] Khởi chạy CARLA Bridge Server..."
    local BRIDGE_ARGS=(--host "$CARLA_HOST" "$OBS_FLAG" "$VIEWER_FLAG" --traj "$TRAJ_PATH")
    [ -n "$OBS_PATH" ] && BRIDGE_ARGS+=(--obs "$OBS_PATH")
    [ -n "$MOBS_PATH" ] && BRIDGE_ARGS+=(--moving-obs "$MOBS_PATH")

    "$PYTHON_BIN" tools/carla_bridge/carla_bridge_server.py "${BRIDGE_ARGS[@]}" &
    PID_BRIDGE=$!

    # 3. Chờ Bridge mở cổng 20050 (Dùng ss kiểm tra LISTEN, TUYỆT ĐỐI KHÔNG connect thử làm hỏng socket)
    echo -n "[AUTOSAR EM] Đang chờ CARLA Bridge khởi tạo"
    local BRIDGE_READY=0
    for i in {1..30}; do
        sleep 1
        echo -n "."
        if ss -lnt 2>/dev/null | grep -q ':20050' || netstat -lnt 2>/dev/null | grep -q ':20050'; then
            BRIDGE_READY=1
            break
        fi
        if ! kill -0 "$PID_BRIDGE" 2>/dev/null; then
            echo " [ERROR] CARLA Bridge đã thoát bất ngờ!"
            return 1
        fi
    done
    if [ "$BRIDGE_READY" -eq 0 ]; then
        echo " [ERROR] Timeout chờ CARLA Bridge mở cổng 20050!"
        return 1
    fi
    echo " [OK]"
    sleep 1

    # 4. Khởi chạy Process 1: PAIO Vehicle Interface (100Hz - ASIL-D)
    echo "[START] Khởi chạy Process 1: PAIO Vehicle Interface (100Hz - ASIL-D)..."
    ./build_linux/paio_vehicle_interface 127.0.0.1 20050 &
    PID_P1=$!
    sleep 1

    # 5. Khởi chạy Process 2: Autonomous Core (50Hz - ASIL-B/D)
    echo "[START] Khởi chạy Process 2: Autonomous Core MPC (50Hz - ASIL-B/D)..."
    ./build_linux/autonomous_core "$TRAJ_PATH" &
    PID_P2=$!
    sleep 1

    # 6. Khởi chạy Process 3: HMI Diagnostics (20Hz - QM) trên màn hình chính
    echo "[START] Khởi chạy Process 3: HMI Diagnostics & Telemetry HUD (20Hz)..."
    echo "===================================================================="
    ./build_linux/hmi_diagnostics simulation_telemetry.csv &
    PID_P3=$!

    # Giám sát: Đóng ngay lập tức khi Process 2 (về đích) xong HOẶC người dùng đóng cửa sổ Viewer
    while kill -0 "$PID_P2" 2>/dev/null && kill -0 "$PID_BRIDGE" 2>/dev/null; do
        sleep 0.1
    done

    cleanup
    PID_BRIDGE="" PID_P1="" PID_P2="" PID_P3=""
    return 0
}

run_testcase_dir() {
    local tc_dir="$1"
    local tc_traj="$tc_dir/reference_trajectory.csv"
    local tc_obs=""
    local tc_mobs=""

    if [ ! -f "$tc_traj" ]; then
        echo "[ERROR] Không tìm thấy $tc_traj"
        return 1
    fi
    [ -f "$tc_dir/obstacles.csv" ] && tc_obs="$tc_dir/obstacles.csv"
    if [ -f "$tc_dir/moving_obstacles.csv" ]; then
        tc_mobs="$tc_dir/moving_obstacles.csv"
    else
        tc_mobs="/tmp/av_empty_moving_obs.csv"
        echo "obstacle_id,wp_index,x,y,speed_ms" > "$tc_mobs"
    fi

    echo ""
    echo "===================================================================="
    echo "  RUNNING TESTCASE: $(basename "$tc_dir")"
    echo "===================================================================="
    run_single_case "$tc_traj" "$tc_obs" "$tc_mobs"
}

if [ "$TC_MODE" = "all" ]; then
    TC_DIRS=(testcase/*/)
    if [ ! -d "${TC_DIRS[0]}" ]; then
        echo "[ERROR] Không tìm thấy testcase nào trong thư mục testcase/"
        exit 1
    fi
    TOTAL=0
    PASSED=0
    for tc_dir in "${TC_DIRS[@]}"; do
        tc_dir="${tc_dir%/}"
        TOTAL=$((TOTAL + 1))
        if run_testcase_dir "$tc_dir"; then
            PASSED=$((PASSED + 1))
        fi
        sleep 2
    done
    echo ""
    echo "===================================================================="
    echo "  HOÀN TẤT TOÀN BỘ TESTCASE: $PASSED / $TOTAL"
    echo "===================================================================="
elif [ "$TC_MODE" = "single" ]; then
    MATCHES=(testcase/"${TC_ID}"-*/ testcase/"${TC_ID}"/)
    TARGET_DIR=""
    for m in "${MATCHES[@]}"; do
        if [ -d "$m" ]; then
            TARGET_DIR="${m%/}"
            break
        fi
    done
    if [ -z "$TARGET_DIR" ]; then
        echo "[ERROR] Không tìm thấy testcase cho mã: --tc-$TC_ID trong thư mục testcase/"
        exit 1
    fi
    run_testcase_dir "$TARGET_DIR"
else
    run_single_case "configs/trajectories/reference_trajectory.csv" "" ""
fi
exit 0
