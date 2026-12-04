#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 1 ]; then
    echo "Usage: $0 <ECU_IP> [MCAST_IP] [PARA_ETC_DIR]"
    echo "Example (Docker para_net): $0 192.168.65.6 224.244.224.245 /opt/para-sdk/etc"
    echo "Example (RPi5 LAN):        $0 192.168.10.2 224.244.224.245 /opt/para-sdk/etc"
    exit 1
fi

ECU_IP="$1"
MCAST_IP="${2:-224.244.224.245}"
PARA_ETC_DIR="${3:-/opt/para-sdk/etc}"

if [ ! -d "$PARA_ETC_DIR" ]; then
    echo "[ERROR] Không tìm thấy thư mục cấu hình PARA: $PARA_ETC_DIR"
    exit 1
fi

python3 - "$ECU_IP" "$MCAST_IP" "$PARA_ETC_DIR" << 'PYEOF'
import glob
import json
import os
import sys

ecu_ip, mcast_ip, etc_dir = sys.argv[1], sys.argv[2], sys.argv[3]

cm_inst_path = os.path.join(etc_dir, "com", "CM_CmModuleInstantiation.json")
if os.path.exists(cm_inst_path):
    with open(cm_inst_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    for ep in data.get("endpoints", []):
        ep["ip-address"] = ecu_ip
    for sd in data.get("sd-endpoints", []):
        sd["ip-address"] = mcast_ip
    with open(cm_inst_path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=4)
        f.write("\n")
    print(f"[OK] Updated {cm_inst_path}: ip={ecu_ip}, sd_mcast={mcast_ip}")

for path in sorted(glob.glob(os.path.join(etc_dir, "com", "someip", "*.json"))):
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    data["unicast-address"] = ecu_ip
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=4)
        f.write("\n")
    print(f"[OK] Updated {path}: unicast-address={ecu_ip}")
PYEOF
