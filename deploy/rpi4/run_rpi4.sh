#!/usr/bin/env bash
# ==============================================================================
# SCRIPT KHỞI CHẠY CONTAINER AUTOSAR TRÊN RASPBERRY PI 4
# Chạy trực tiếp trên Raspberry Pi OS 64-bit / Ubuntu Server ARM64
# ==============================================================================

set -e

IMAGE_NAME="av-mpc-rpi4:latest"

echo "===================================================================="
echo "    KHỞI CHẠY AUTONOMOUS VEHICLE MPC TRÊN RASPBERRY PI 4 (ARM64)    "
echo "===================================================================="

# Cấu hình thiết bị phần cứng (cáp USB nối vi điều khiển STM32/Arduino, GPS/IMU)
DEVICE_FLAGS=()
if [ -e "/dev/ttyUSB0" ]; then
    DEVICE_FLAGS+=("--device=/dev/ttyUSB0")
    echo "[HARDWARE] Đã phát hiện cổng kết nối xe: /dev/ttyUSB0"
fi
if [ -e "/dev/ttyACM0" ]; then
    DEVICE_FLAGS+=("--device=/dev/ttyACM0")
    echo "[HARDWARE] Đã phát hiện cổng kết nối xe: /dev/ttyACM0"
fi

# Đảm bảo container nền av_mpc_daemon luôn sẵn sàng (tránh tốn >2 phút tạo mới mỗi lần chạy)
CONTAINER_NAME="av_mpc_daemon"
if ! docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    echo "[DOCKER] Khởi tạo container nền $CONTAINER_NAME (chỉ mất thời gian ở lần đầu)..."
    docker run -d \
        --name "$CONTAINER_NAME" \
        --restart unless-stopped \
        --net=host \
        --ipc=host \
        "${DEVICE_FLAGS[@]}" \
        --entrypoint sleep \
        "$IMAGE_NAME" infinity >/dev/null
elif [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER_NAME" 2>/dev/null)" != "true" ]; then
    echo "[DOCKER] Đang khởi động lại $CONTAINER_NAME..."
    docker start "$CONTAINER_NAME" >/dev/null
fi

# Chạy Execution Manager bên trong container đang sống (< 1 giây)
docker exec "$CONTAINER_NAME" /app/docker_autosar_em.sh "$@"
