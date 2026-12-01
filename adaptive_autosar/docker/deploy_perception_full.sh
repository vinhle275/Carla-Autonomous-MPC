#!/usr/bin/env bash
set -euo pipefail

echo "=== [1/5] D? h?m Hash n?i b? c?a PARA R25-11 ==="
HASH_PAIR=$(python3 - << 'PYEOF'
import hashlib, struct

KNOWN = [
    ("VehicleStateEvent", 117016197),
    ("TrajectoryEvent", 223625929),
    ("ControlCommandEvent", -963117528),
]

def to_i32(x):
    x &= 0xFFFFFFFF
    return x - 0x100000000 if x & 0x80000000 else x

def candidates(s):
    d = hashlib.md5(s.encode("utf-8")).digest()
    hd = hashlib.md5(s.encode("utf-8")).hexdigest()
    res = {}
    for off in (0, 4, 8, 12):
        res[f"le_{off}"] = struct.unpack_from("<i", d, off)[0]
        res[f"be_{off}"] = struct.unpack_from(">i", d, off)[0]
    w_le = struct.unpack("<4I", d)
    w_be = struct.unpack(">4I", d)
    res["xor_le"] = to_i32(w_le[0] ^ w_le[1] ^ w_le[2] ^ w_le[3])
    res["xor_be"] = to_i32(w_be[0] ^ w_be[1] ^ w_be[2] ^ w_be[3])
    res["hex_head"] = to_i32(int(hd[:8], 16))
    res["hex_tail"] = to_i32(int(hd[-8:], 16))
    return res

matched_key = None
for k in candidates("VehicleStateEvent"):
    if all(candidates(ev)[k] == exp for ev, exp in KNOWN):
        matched_key = k
        break

if matched_key:
    h_obs = candidates("ObstaclesEvent")[matched_key]
    h_cor = candidates("CorridorEvent")[matched_key]
    print(f"{h_obs} {h_cor}")
else:
    print("NOT_FOUND")
PYEOF
)

if [[ "$HASH_PAIR" == "NOT_FOUND" ]]; then
    echo "[ERROR] Ch?a kh?p c?ng th?c Hash t? ??ng. ?ang tr?ch xu?t th?ng tin t? libpara_com.so..."
    strings /opt/para-sdk/lib/libpara_com.so | grep -E "SubscribeEvent|event-id|events" | head -n 25
    exit 1
fi

HASH_OBS=$(echo "$HASH_PAIR" | awk '{print $1}')
HASH_COR=$(echo "$HASH_PAIR" | awk '{print $2}')
echo "-> ?? kh?p Hash: ObstaclesEvent=$HASH_OBS, CorridorEvent=$HASH_COR"

echo "=== [2/5] Sinh m? ngu?n C++ v? Manifest cho RPort_Perception (ServiceId=4098) ==="
APP_DIR="/workspace/MpcControllerAppType_Process"
mkdir -p \
    "$APP_DIR/include/perception" \
    "$APP_DIR/src/perception" \
    "$APP_DIR/manifest/interface/MpcControllerAppType/AA"

cat << 'EOF' > "$APP_DIR/include/impl_type_obstacleactor.h"
#ifndef PARA_ARA_COM_GEN_CPP_IMPL_TYPE_OBSTACLEACTOR_H
#define PARA_ARA_COM_GEN_CPP_IMPL_TYPE_OBSTACLEACTOR_H

#include <cstdint>
#include "para/serialization/base/structure.h"

struct ObstacleActor
{
    std::int32_t id{};
    double x{};
    double y{};
    double z{};
    double yaw_rad{};
    double extent_x{};
    double extent_y{};
    double vx{};
    double vy{};
    std::uint8_t is_vehicle{};

    PARA_STRUCTURE(ObstacleActor, id, x, y, z, yaw_rad, extent_x, extent_y, vx, vy, is_vehicle);
};

#endif
EOF

cat << 'EOF' > "$APP_DIR/include/impl_type_obstacleactorlist.h"
#ifndef PARA_ARA_COM_GEN_CPP_IMPL_TYPE_OBSTACLEACTORLIST_H
#define PARA_ARA_COM_GEN_CPP_IMPL_TYPE_OBSTACLEACTORLIST_H

#include "ara/core/vector.h"
#include "impl_type_obstacleactor.h"

using ObstacleActorList = ara::core::Vector<ObstacleActor>;

#endif
EOF

cat << 'EOF' > "$APP_DIR/include/impl_type_roadcorridorstate.h"
#ifndef PARA_ARA_COM_GEN_CPP_IMPL_TYPE_ROADCORRIDORSTATE_H
#define PARA_ARA_COM_GEN_CPP_IMPL_TYPE_ROADCORRIDORSTATE_H

#include <cstdint>
#include "para/serialization/base/structure.h"

struct RoadCorridorState
{
    double map_road_min{-0.45};
    double map_road_max{3.90};
    std::uint8_t map_is_yellow_solid{1};
    std::uint8_t is_junction{0};

    PARA_STRUCTURE(RoadCorridorState, map_road_min, map_road_max, map_is_yellow_solid, is_junction);
};

#endif
EOF

cat << 'EOF' > "$APP_DIR/include/perception/perceptionserviceinterface_common.h"
#ifndef PARA_COM_GEN_PERCEPTION_PERCEPTIONSERVICEINTERFACE_COMMON_H
#define PARA_COM_GEN_PERCEPTION_PERCEPTIONSERVICEINTERFACE_COMMON_H

#include "ara/com/com_fwd.h"
#include "impl_type_obstacleactor.h"
#include "impl_type_obstacleactorlist.h"
#include "impl_type_roadcorridorstate.h"
#include <cstdint>

namespace perception {
namespace common {

class PerceptionServiceInterface
{
public:
    std::uint32_t serviceContractVersionMajor = 1;
    std::uint32_t serviceContractVersionMinor = 0;
    static const ara::com::ServiceIdentifierType serviceIdentifier;
    static const ara::com::ServiceVersionType serviceVersion;
};

} // namespace common
} // namespace perception

#endif
EOF

cat << 'EOF' > "$APP_DIR/src/perception/perceptionserviceinterface_common.cpp"
#include "perception/perceptionserviceinterface_common.h"

namespace perception {
namespace common {

const ara::com::ServiceIdentifierType PerceptionServiceInterface::serviceIdentifier{};
const ara::com::ServiceVersionType PerceptionServiceInterface::serviceVersion{};

} // namespace common
} // namespace perception
EOF

cat << EOF > "$APP_DIR/include/perception/perceptionserviceinterface_proxy.h"
#ifndef PARA_COM_GEN_PERCEPTION_PERCEPTIONSERVICEINTERFACE_PROXY_H
#define PARA_COM_GEN_PERCEPTION_PERCEPTIONSERVICEINTERFACE_PROXY_H

#include "para/com/proxy/event.h"
#include "para/com/proxy/proxy.h"
#include "perception/perceptionserviceinterface_common.h"

namespace perception {
namespace proxy {

namespace events {
using ObstaclesEvent = ::para::com::proxy::Event<::ObstacleActorList>;
using CorridorEvent  = ::para::com::proxy::Event<::RoadCorridorState>;
} // namespace events

class PerceptionServiceInterfaceProxy
    : public common::PerceptionServiceInterface
    , public ::para::com::proxy::Proxy
{
public:
    explicit PerceptionServiceInterfaceProxy(const HandleType& handle)
        : Proxy(handle)
        , ObstaclesEvent(handle, ${HASH_OBS}, {}, mInterface)
        , CorridorEvent(handle, ${HASH_COR}, {}, mInterface)
    {
    }

    static ara::core::Result<PerceptionServiceInterfaceProxy> Create(const HandleType& handle) noexcept
    {
        try
        {
            return PerceptionServiceInterfaceProxy{handle};
        }
        catch (const ara::com::ComException& e)
        {
            return ara::core::Result<PerceptionServiceInterfaceProxy>(e.Error());
        }
    }

public:
    events::ObstaclesEvent ObstaclesEvent;
    events::CorridorEvent CorridorEvent;
};

} // namespace proxy
} // namespace perception

#endif
EOF

cat << 'EOF' > "$APP_DIR/include/mpccontrollerapptype_process/aa/port/rport_perception.h"
#ifndef MPC_RPORT_PERCEPTION_H
#define MPC_RPORT_PERCEPTION_H

#include "ara/log/logger.h"
#include "perception/perceptionserviceinterface_proxy.h"
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>

namespace mpccontrollerapptype_process {
namespace aa {
namespace port {

class RPort_Perception
{
public:
    using ObstaclesCallback = std::function<void(const ObstacleActorList&)>;
    using CorridorCallback  = std::function<void(const RoadCorridorState&)>;

    RPort_Perception();
    ~RPort_Perception();

    void Start();
    void Terminate();

    void RegisterObstaclesHandler(ObstaclesCallback cb);
    void RegisterCorridorHandler(CorridorCallback cb);

    void PollEvents();
    bool IsConnected() const { return m_found.load(); }

private:
    void Find(ara::com::ServiceHandleContainer<perception::proxy::PerceptionServiceInterfaceProxy::HandleType> handles,
              ara::com::FindServiceHandle findHandle);
    void SubscribeEvents();

private:
    ara::log::Logger& m_logger;
    std::atomic_bool m_running{false};
    std::atomic_bool m_found{false};
    std::mutex m_mutex;

    std::unique_ptr<perception::proxy::PerceptionServiceInterfaceProxy> m_proxy;
    std::unique_ptr<ara::com::FindServiceHandle> m_findHandle;

    ObstaclesCallback m_obstaclesCallback;
    CorridorCallback m_corridorCallback;
};

} // namespace port
} // namespace aa
} // namespace mpccontrollerapptype_process

#endif
EOF

cat << 'EOF' > "$APP_DIR/src/mpccontrollerapptype_process/aa/port/rport_perception.cpp"
#include "mpccontrollerapptype_process/aa/port/rport_perception.h"

namespace mpccontrollerapptype_process {
namespace aa {
namespace port {

RPort_Perception::RPort_Perception()
    : m_logger(ara::log::CreateLogger("MPC_", "PERC", ara::log::LogLevel::kDebug))
{
}

RPort_Perception::~RPort_Perception()
{
    Terminate();
}

void RPort_Perception::RegisterObstaclesHandler(ObstaclesCallback cb)
{
    m_obstaclesCallback = std::move(cb);
}

void RPort_Perception::RegisterCorridorHandler(CorridorCallback cb)
{
    m_corridorCallback = std::move(cb);
}

void RPort_Perception::Start()
{
    m_logger.LogInfo() << "[RPort_Perception] Starting StartFindService (ServiceId=4098)...";
    ara::core::InstanceSpecifier specifier{"MpcControllerAppType/AA/RPort_Perception"};

    auto handler = [this](ara::com::ServiceHandleContainer<perception::proxy::PerceptionServiceInterfaceProxy::HandleType> handles,
                          ara::com::FindServiceHandle findHandle) {
        this->Find(handles, findHandle);
    };

    auto res = perception::proxy::PerceptionServiceInterfaceProxy::StartFindService(handler, specifier);
    if (!res.HasValue())
    {
        m_logger.LogError() << "[RPort_Perception] StartFindService failed: " << res.Error().Message();
    }
    m_running = true;
}

void RPort_Perception::Terminate()
{
    m_running = false;
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_proxy)
    {
        m_proxy->ObstaclesEvent.Unsubscribe();
        m_proxy->CorridorEvent.Unsubscribe();
        if (m_findHandle)
        {
            m_proxy->StopFindService(*m_findHandle);
        }
        m_proxy.reset();
        m_found = false;
    }
}

void RPort_Perception::Find(
    ara::com::ServiceHandleContainer<perception::proxy::PerceptionServiceInterfaceProxy::HandleType> handles,
    ara::com::FindServiceHandle findHandle)
{
    if (handles.empty()) return;

    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_proxy) return;

    for (const auto& handle : handles)
    {
        if (handle.GetServiceHandle().serviceId == 4098)
        {
            m_logger.LogInfo() << "[RPort_Perception] Found ServiceId=4098 InstanceId=" << handle.GetServiceHandle().instanceId;
            m_proxy = std::make_unique<perception::proxy::PerceptionServiceInterfaceProxy>(handle);
            m_findHandle = std::make_unique<ara::com::FindServiceHandle>(findHandle);
            m_found = true;
            SubscribeEvents();
            break;
        }
    }
}

void RPort_Perception::SubscribeEvents()
{
    if (!m_proxy) return;

    auto subObs = m_proxy->ObstaclesEvent.Subscribe(5);
    if (subObs.HasValue())
    {
        m_logger.LogInfo() << "[RPort_Perception] Subscribed to ObstaclesEvent (EventId=1)";
        m_proxy->ObstaclesEvent.SetReceiveHandler([this]() { this->PollEvents(); });
    }

    auto subCor = m_proxy->CorridorEvent.Subscribe(5);
    if (subCor.HasValue())
    {
        m_logger.LogInfo() << "[RPort_Perception] Subscribed to CorridorEvent (EventId=2)";
        m_proxy->CorridorEvent.SetReceiveHandler([this]() { this->PollEvents(); });
    }
}

void RPort_Perception::PollEvents()
{
    if (!m_running || !m_found) return;

    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_proxy) return;

    if (m_proxy->ObstaclesEvent.GetSubscriptionState() == ara::com::SubscriptionState::kSubscribed)
    {
        auto r1 = m_proxy->ObstaclesEvent.GetNewSamples([this](auto samplePtr) {
            if (m_obstaclesCallback && samplePtr) m_obstaclesCallback(*samplePtr);
        });
        if (!r1.HasValue())
        {
            m_logger.LogWarn() << "[RPort_Perception] ObstaclesEvent GetNewSamples err: " << r1.Error().Message();
        }
    }

    if (m_proxy->CorridorEvent.GetSubscriptionState() == ara::com::SubscriptionState::kSubscribed)
    {
        auto r2 = m_proxy->CorridorEvent.GetNewSamples([this](auto samplePtr) {
            if (m_corridorCallback && samplePtr) m_corridorCallback(*samplePtr);
        });
        if (!r2.HasValue())
        {
            m_logger.LogWarn() << "[RPort_Perception] CorridorEvent GetNewSamples err: " << r2.Error().Message();
        }
    }
}

} // namespace port
} // namespace aa
} // namespace mpccontrollerapptype_process
EOF

cat << 'EOF' > "$APP_DIR/manifest/interface/MpcControllerAppType/AA/RPort_Perception.json"
{
    "generation-by" : "PARA, PopcornSAR",
    "autosar-version" : "R25-11",
    "manifest-type" : "service-instance-manifest",
    "port-type" : "rport",
    "instance-specifier" : "MpcControllerAppType/AA/RPort_Perception",
    "service-protocol" : "someip",
    "service-instance-name" : "PerceptionService_ConsumerInstance",
    "service-name" : "PerceptionServiceInterface",
    "service-id" : "4098",
    "instance-id" : "1",
    "major-version" : "1",
    "minor-version" : "ANY",
    "client-id" : "40981",
    "events" : [
        {
            "name" : "ObstaclesEvent",
            "event-id" : "1",
            "transport" : "udp",
            "max-segment-len" : "0",
            "separation-time" : "0.0"
        },
        {
            "name" : "CorridorEvent",
            "event-id" : "2",
            "transport" : "udp",
            "max-segment-len" : "0",
            "separation-time" : "0.0"
        }
    ],
    "methods" : [
    ],
    "fields" : [
    ]
}
EOF

echo "=== [3/5] C?p nh?t StubMpcController, MpcControllerAppType & CMakeLists.txt ==="
cat << 'EOF' > "$APP_DIR/include/mpc/stub_mpc_controller.h"
#ifndef MPC_STUB_MPC_CONTROLLER_H
#define MPC_STUB_MPC_CONTROLLER_H

#include "impl_type_obstacleactorlist.h"
#include "impl_type_roadcorridorstate.h"
#include "impl_type_trajectorylist.h"
#include "impl_type_trajectorypoint.h"
#include "impl_type_vehiclecontrolcmd.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>

namespace mpc {

class StubMpcController
{
public:
    StubMpcController();
    ~StubMpcController();

    void UpdateVehicleState(const TrajectoryPoint& state);
    void UpdateReferenceTrajectory(const TrajectoryList& trajectory);
    void UpdateObstacles(const ObstacleActorList& obstacles);
    void UpdateRoadCorridor(const RoadCorridorState& corridor);

    VehicleControlCmd ComputeControlCommand();

    bool HasVehicleState() const;
    double GetLastSolveTimeMs() const;
    bool IsLastSolveSuccess() const;
    std::size_t GetDetectedObstacleCount() const;
    double GetYellowLineDistanceM() const;
    bool IsEmergencyBrakeActive() const;
    bool IsRoadblockActive() const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;

    mutable std::mutex m_mutex;
    TrajectoryPoint m_currentState{};
    TrajectoryList m_referenceTrajectory{};
    ObstacleActorList m_latestObstacles{};
    RoadCorridorState m_latestCorridor{};

    bool m_hasState{false};
    bool m_hasTrajectory{false};
    bool m_hasLiveCorridor{false};

    std::uint64_t m_stepCounter{0};
    double m_lastSolveTimeMs{0.0};
    bool m_lastSolveSuccess{false};
    std::size_t m_lastObstacleCount{0};
    double m_lastYellowDistanceM{1.75};
    bool m_lastEmergency{false};
    bool m_lastRoadblock{false};
};

} // namespace mpc

#endif
EOF

cat << 'EOF' > "$APP_DIR/src/mpc/stub_mpc_controller.cpp"
#include "mpc/stub_mpc_controller.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <vector>

#include "common/autosar_types.hpp"
#include "common/config_constants.hpp"
#include "common/frenet_utils.hpp"
#include "mpc_core/linearized_mpc_controller.hpp"
#include "perception_core/obstacle_detector.hpp"
#include "perception_core/road_corridor.hpp"
#include "perception_core/yellow_line_detector.hpp"
#include "safety_guard/emergency_safety_manager.hpp"

namespace mpc {

struct StubMpcController::Impl {
    av::perception::RoadCorridorTracker corridor_tracker;
    av::perception::ObstacleDetector obstacle_detector;
    av::perception::YellowLineDetector yellow_detector;
    av::safety::EmergencySafetyManager safety_manager;
    av::mpc::LinearizedMpcController solver{av::config::MPC_N, av::config::DT_MPC};

    std::vector<double> traj_x;
    std::vector<double> traj_y;
    std::vector<double> traj_theta;
    std::vector<double> traj_v;
    std::vector<double> traj_s;
    size_t current_idx{0};

    std::chrono::steady_clock::time_point last_cycle_clock{};
    bool has_prev_clock{false};
};

StubMpcController::StubMpcController()
    : m_impl(std::make_unique<Impl>())
{
}

StubMpcController::~StubMpcController() = default;

void StubMpcController::UpdateVehicleState(const TrajectoryPoint& state)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_currentState = state;
    m_hasState = true;
}

void StubMpcController::UpdateObstacles(const ObstacleActorList& obstacles)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_latestObstacles = obstacles;
}

void StubMpcController::UpdateRoadCorridor(const RoadCorridorState& corridor)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_latestCorridor = corridor;
    m_hasLiveCorridor = true;
}

void StubMpcController::UpdateReferenceTrajectory(const TrajectoryList& trajectory)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (trajectory.empty()) {
        return;
    }

    if (m_hasTrajectory && m_referenceTrajectory.size() == trajectory.size()) {
        const auto& old_first = m_referenceTrajectory.front();
        const auto& new_first = trajectory.front();
        const auto& old_last  = m_referenceTrajectory.back();
        const auto& new_last  = trajectory.back();
        if (std::hypot(old_first.x - new_first.x, old_first.y - new_first.y) < 1e-4 &&
            std::hypot(old_last.x - new_last.x, old_last.y - new_last.y) < 1e-4) {
            m_referenceTrajectory = trajectory;
            return;
        }
    }

    m_referenceTrajectory = trajectory;

    TrajectoryList padded = trajectory;
    if (padded.size() == 1) {
        TrajectoryPoint p1 = padded.front();
        p1.x += 2.0 * std::cos(p1.yaw);
        p1.y += 2.0 * std::sin(p1.yaw);
        padded.push_back(p1);
    }

    const size_t n = padded.size();
    m_impl->traj_x.resize(n);
    m_impl->traj_y.resize(n);
    m_impl->traj_theta.resize(n);
    m_impl->traj_v.resize(n);
    m_impl->traj_s.assign(n, 0.0);

    for (size_t i = 0; i < n; ++i) {
        m_impl->traj_x[i]     = padded[i].x;
        m_impl->traj_y[i]     = padded[i].y;
        m_impl->traj_theta[i] = padded[i].yaw;
        m_impl->traj_v[i]     = padded[i].v_ref;
        if (i > 0) {
            m_impl->traj_s[i] = m_impl->traj_s[i - 1] +
                std::hypot(m_impl->traj_x[i] - m_impl->traj_x[i - 1],
                           m_impl->traj_y[i] - m_impl->traj_y[i - 1]);
        }
    }

    av::math::unwrap_angles(m_impl->traj_theta);
    m_impl->corridor_tracker.build_trajectory_corridor(
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_s);
    m_impl->corridor_tracker.load_opendrive_corridor_cache(
        "/workspace/mpc_upstream/configs/trajectories/opendrive_corridor_cache.csv");

    m_impl->solver.set_global_trajectory(
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_v);
    m_impl->solver.set_corridor_tracker(&m_impl->corridor_tracker);
    m_impl->obstacle_detector.clear_memory();
    m_impl->safety_manager.reset();
    m_impl->yellow_detector.reset_hold();
    m_impl->current_idx = 0;
    m_hasTrajectory = true;
}

bool StubMpcController::HasVehicleState() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_hasState;
}

double StubMpcController::GetLastSolveTimeMs() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastSolveTimeMs;
}

bool StubMpcController::IsLastSolveSuccess() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastSolveSuccess;
}

std::size_t StubMpcController::GetDetectedObstacleCount() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastObstacleCount;
}

double StubMpcController::GetYellowLineDistanceM() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastYellowDistanceM;
}

bool StubMpcController::IsEmergencyBrakeActive() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastEmergency;
}

bool StubMpcController::IsRoadblockActive() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastRoadblock;
}

VehicleControlCmd StubMpcController::ComputeControlCommand()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    ++m_stepCounter;

    VehicleControlCmd cmd{};
    cmd.steering_angle = 0.0f;
    cmd.acceleration   = 0.0f;

    if (!m_hasState || !m_hasTrajectory || m_impl->traj_x.size() < 2) {
        m_lastSolveTimeMs = 0.0;
        m_lastSolveSuccess = false;
        return cmd;
    }

    const auto t_now = std::chrono::steady_clock::now();
    double dt_loop = 0.05;
    if (m_impl->has_prev_clock) {
        dt_loop = std::chrono::duration<double>(t_now - m_impl->last_cycle_clock).count();
        dt_loop = std::clamp(dt_loop, 0.02, 0.15);
    }
    m_impl->last_cycle_clock = t_now;
    m_impl->has_prev_clock = true;

    const double x0         = m_currentState.x;
    const double y0         = m_currentState.y;
    const double theta0_raw = m_currentState.yaw;
    const double v0         = m_currentState.v_ref;

    if (m_impl->current_idx < m_impl->traj_x.size()) {
        const double dist_to_hint = std::hypot(
            x0 - m_impl->traj_x[m_impl->current_idx],
            y0 - m_impl->traj_y[m_impl->current_idx]);
        if (dist_to_hint > 10.0) {
            m_impl->current_idx = 0;
            m_impl->solver.reset_nominal();
            m_impl->obstacle_detector.clear_memory();
            m_impl->safety_manager.reset();
        }
    }

    const auto proj = av::math::project_to_frenet(
        x0, y0,
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_s,
        m_impl->current_idx);
    m_impl->current_idx = proj.closest_idx;

    if (m_impl->current_idx >= m_impl->traj_x.size() - 2) {
        m_lastSolveTimeMs = 0.0;
        m_lastSolveSuccess = true;
        cmd.steering_angle = 0.0f;
        cmd.acceleration   = static_cast<float>(av::config::MAX_BRAKING_MS2);
        return cmd;
    }

    std::vector<double> x_ref, y_ref, theta_ref, v_ref;
    av::math::get_ref_trajectory(
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_v, m_impl->traj_s,
        m_impl->current_idx, x0, y0, av::config::MPC_N, av::config::DT_MPC,
        x_ref, y_ref, theta_ref, v_ref);

    const double theta0 = theta_ref[0] + av::math::normalize_angle(theta0_raw - theta_ref[0]);
    const std::array<double, 4> x_state = {x0, y0, theta0, v0};

    bool is_junction    = false;
    bool map_has_yellow = true;
    double map_rmin     = av::config::STANDARD_ROAD_MIN_M;
    double map_rmax     = av::config::STANDARD_ROAD_MAX_M;

    if (m_hasLiveCorridor) {
        is_junction    = (m_latestCorridor.is_junction != 0);
        map_has_yellow = (m_latestCorridor.map_is_yellow_solid != 0);
        map_rmin       = m_latestCorridor.map_road_min;
        map_rmax       = m_latestCorridor.map_road_max;
        m_impl->corridor_tracker.update_live_map_bounds(
            m_impl->current_idx, map_rmin, map_rmax, map_has_yellow, is_junction);
    } else {
        const auto fallback_c = m_impl->corridor_tracker.get_corridor_at_idx(m_impl->current_idx);
        map_rmin       = fallback_c.road_min;
        map_rmax       = fallback_c.road_max;
        map_has_yellow = fallback_c.is_yellow_solid;
        is_junction    = fallback_c.is_junction;
    }

    const auto lane_res = m_impl->yellow_detector.detect_from_features(
        x0, y0, theta0_raw, x_ref[0], y_ref[0], theta_ref[0],
        map_has_yellow, m_impl->solver.is_roadblock(), is_junction, dt_loop,
        map_rmin, map_rmax);
    m_impl->solver.update_yellow_line_constraint(lane_res, dt_loop);
    m_lastYellowDistanceM = lane_res.d_yellow_line_m;

    auto corridor_data = m_impl->corridor_tracker.get_horizon_corridor(
        m_impl->current_idx, av::config::MPC_N);
    corridor_data.is_junction = is_junction;

    std::vector<av::perception::RawActorData> raw_actors;
    raw_actors.reserve(m_latestObstacles.size());
    for (const auto& obs : m_latestObstacles) {
        av::perception::RawActorData pkt{};
        pkt.id         = obs.id;
        pkt.x          = obs.x;
        pkt.y          = obs.y;
        pkt.z          = obs.z;
        pkt.yaw_rad    = obs.yaw_rad;
        pkt.extent_x   = obs.extent_x;
        pkt.extent_y   = obs.extent_y;
        pkt.vx         = obs.vx;
        pkt.vy         = obs.vy;
        pkt.is_vehicle = obs.is_vehicle;
        raw_actors.push_back(pkt);
    }

    const auto detected_obs = m_impl->obstacle_detector.process_scan(
        x0, y0, theta0_raw, raw_actors,
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_s,
        m_impl->current_idx, dt_loop);
    m_lastObstacleCount = detected_obs.size();

    const auto safety_info = m_impl->safety_manager.update(
        x0, y0, theta0_raw, v0, detected_obs, dt_loop);
    m_lastEmergency = safety_info.is_emergency;

    double steer_cmd = 0.0;
    double accel_cmd = 0.0;

    if (safety_info.is_emergency) {
        m_impl->solver.reset_nominal();
        m_lastSolveTimeMs = 0.0;
        m_lastSolveSuccess = true;
        steer_cmd = 0.0;
        accel_cmd = av::config::MAX_BRAKING_MS2;
    } else {
        if (safety_info.mode_changed) {
            m_impl->solver.reset_nominal();
        }

        const auto t_solve_start = std::chrono::steady_clock::now();
        const auto mpc_res = m_impl->solver.solve(
            x_state, x_ref, y_ref, theta_ref, v_ref,
            detected_obs, corridor_data, dt_loop);
        const auto t_solve_end = std::chrono::steady_clock::now();

        m_lastSolveTimeMs = std::chrono::duration<double, std::milli>(t_solve_end - t_solve_start).count();
        m_lastSolveSuccess = mpc_res.is_success;

        if (mpc_res.is_success) {
            steer_cmd = mpc_res.steer_rad;
            accel_cmd = mpc_res.acceleration_m_s2;
        } else {
            steer_cmd = 0.0;
            accel_cmd = -1.0;
        }

        if (m_impl->solver.is_roadblock_stopped()) {
            steer_cmd = 0.0;
            accel_cmd = std::min(accel_cmd, -1.2);
        }

        if (lane_res.line_type == av::types::LineType::SOLID && lane_res.d_yellow_line_m <= 1.05) {
            const double v_lat_ego = v0 * std::sin(theta0 - theta_ref[0]);
            if (m_impl->solver.is_roadblock() ||
                (lane_res.d_yellow_line_m <= 1.00 && v_lat_ego < -0.05 && v0 > 0.5)) {
                steer_cmd = std::max(0.05, steer_cmd);
                accel_cmd = av::config::MAX_BRAKING_MS2;
            } else if (v_lat_ego < -0.02) {
                const double push_right = std::clamp(0.02 + (1.05 - lane_res.d_yellow_line_m) * 0.25, 0.02, 0.06);
                steer_cmd = std::max(push_right, steer_cmd);
            }
        }
    }

    m_lastRoadblock = m_impl->solver.is_roadblock();

    const double steer_clamped = std::clamp(
        steer_cmd, -av::config::MAX_WHEEL_ANGLE_RAD, av::config::MAX_WHEEL_ANGLE_RAD);
    const double accel_clamped = std::clamp(
        accel_cmd, av::config::MAX_BRAKING_MS2, av::config::MAX_ACCELERATION_MS2);

    cmd.steering_angle = static_cast<float>(steer_clamped);
    cmd.acceleration   = static_cast<float>(accel_clamped);
    return cmd;
}

} // namespace mpc
EOF

cat << 'EOF' > "$APP_DIR/include/mpccontrollerapptype_process/aa/mpccontrollerapptype.h"
#ifndef PARA_AA_GEN_SOFTWARE_COMPONENT_MPCCONTROLLERAPPTYPE_AA_H
#define PARA_AA_GEN_SOFTWARE_COMPONENT_MPCCONTROLLERAPPTYPE_AA_H

#include "ara/log/logger.h"
#include "mpc/stub_mpc_controller.h"
#include "mpccontrollerapptype_process/aa/port/pport_vehiclecontrol.h"
#include "mpccontrollerapptype_process/aa/port/rport_perception.h"
#include "mpccontrollerapptype_process/aa/port/rport_vehiclemotion.h"
#include <atomic>
#include <memory>

namespace mpccontrollerapptype_process {
namespace aa {

class MpcControllerAppType
{
public:
    MpcControllerAppType();
    ~MpcControllerAppType();

    bool Initialize();
    void Start();
    void Terminate();
    void Run();

private:
    void ControlLoop();

private:
    std::atomic_bool m_running{false};
    ara::log::Logger& m_logger;
    std::unique_ptr<port::RPort_VehicleMotion> m_rportVehicleMotion;
    std::unique_ptr<port::RPort_Perception> m_rportPerception;
    std::unique_ptr<port::PPort_VehicleControl> m_pportVehicleControl;
    mpc::StubMpcController m_mpcController;
};

} // namespace aa
} // namespace mpccontrollerapptype_process

#endif
EOF

cat << 'EOF' > "$APP_DIR/src/mpccontrollerapptype_process/aa/mpccontrollerapptype.cpp"
#include "mpccontrollerapptype_process/aa/mpccontrollerapptype.h"
#include <chrono>
#include <thread>

namespace mpccontrollerapptype_process {
namespace aa {

MpcControllerAppType::MpcControllerAppType()
    : m_running{false}
    , m_logger(ara::log::CreateLogger("MPC_", "SWC", ara::log::LogLevel::kDebug))
{
}

MpcControllerAppType::~MpcControllerAppType() = default;

bool MpcControllerAppType::Initialize()
{
    m_logger.LogInfo() << "MpcControllerAppType::Initialize (Motion + Perception + SafetyGuard)";

    m_rportVehicleMotion  = std::make_unique<port::RPort_VehicleMotion>();
    m_rportPerception     = std::make_unique<port::RPort_Perception>();
    m_pportVehicleControl = std::make_unique<port::PPort_VehicleControl>();

    m_rportVehicleMotion->RegisterVehicleStateHandler([this](const TrajectoryPoint& state) {
        m_mpcController.UpdateVehicleState(state);
    });

    m_rportVehicleMotion->RegisterTrajectoryHandler([this](const TrajectoryList& traj) {
        m_mpcController.UpdateReferenceTrajectory(traj);
    });

    m_rportPerception->RegisterObstaclesHandler([this](const ObstacleActorList& obstacles) {
        m_mpcController.UpdateObstacles(obstacles);
    });

    m_rportPerception->RegisterCorridorHandler([this](const RoadCorridorState& corridor) {
        m_mpcController.UpdateRoadCorridor(corridor);
    });

    return true;
}

void MpcControllerAppType::Start()
{
    m_logger.LogInfo() << "MpcControllerAppType::Start";
    m_pportVehicleControl->Start();
    m_rportVehicleMotion->Start();
    m_rportPerception->Start();
}

void MpcControllerAppType::Terminate()
{
    m_logger.LogInfo() << "MpcControllerAppType::Terminate";
    m_running = false;
    if (m_rportPerception)     m_rportPerception->Terminate();
    if (m_rportVehicleMotion)  m_rportVehicleMotion->Terminate();
    if (m_pportVehicleControl) m_pportVehicleControl->Terminate();
}

void MpcControllerAppType::Run()
{
    m_logger.LogInfo() << "MpcControllerAppType::Run (20Hz QP-MPC + ObstacleAvoidance + YellowShield started)";
    m_running = true;
    ControlLoop();
}

void MpcControllerAppType::ControlLoop()
{
    constexpr auto loop_period = std::chrono::milliseconds(50);
    std::uint64_t tick = 0;

    while (m_running)
    {
        const auto t_cycle_start = std::chrono::steady_clock::now();

        m_rportVehicleMotion->PollEvents();
        m_rportPerception->PollEvents();

        VehicleControlCmd cmd = m_mpcController.ComputeControlCommand();
        m_pportVehicleControl->SendControlCommand(cmd);

        const double solve_ms = m_mpcController.GetLastSolveTimeMs();
        if (solve_ms > 40.0)
        {
            m_logger.LogWarn() << "[RT-BUDGET WARNING] MPC solve_ms=" << solve_ms
                               << " ms (budget=50.0 ms)";
        }

        if (++tick % 20 == 0)
        {
            m_logger.LogInfo() << "[TX QP-MPC] motion=" << m_rportVehicleMotion->IsConnected()
                               << " perc=" << m_rportPerception->IsConnected()
                               << " obs=" << m_mpcController.GetDetectedObstacleCount()
                               << " d_yl=" << m_mpcController.GetYellowLineDistanceM()
                               << " emg=" << m_mpcController.IsEmergencyBrakeActive()
                               << " rb=" << m_mpcController.IsRoadblockActive()
                               << " solve_ms=" << solve_ms
                               << " steer=" << cmd.steering_angle
                               << " accel=" << cmd.acceleration;
        }

        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t_cycle_start);
        if (elapsed < loop_period)
        {
            std::this_thread::sleep_for(loop_period - elapsed);
        }
    }
}

} // namespace aa
} // namespace mpccontrollerapptype_process
EOF

cat << 'EOF' > "$APP_DIR/src/CMakeLists.txt"
set(MPC_UPSTREAM_DIR ${CMAKE_SOURCE_DIR}/mpc_upstream)

add_library(av_osqp_static STATIC
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/algebra_libs.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/auxil.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/csc_math.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/csc_utils.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/error.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/kkt.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/matrix.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/osqp_api.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/qdldl.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/qdldl_interface.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/scaling.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/util.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/vector.c
)
target_include_directories(av_osqp_static
    PUBLIC  ${MPC_UPSTREAM_DIR}/third_party/osqp/inc/public
    PRIVATE ${MPC_UPSTREAM_DIR}/third_party/osqp/inc/private
)

add_library(av_common INTERFACE)
target_include_directories(av_common INTERFACE ${MPC_UPSTREAM_DIR}/libs)

add_library(av_safety_guard STATIC
    ${MPC_UPSTREAM_DIR}/libs/safety_guard/collision_danger_zone.cpp
    ${MPC_UPSTREAM_DIR}/libs/safety_guard/emergency_safety_manager.cpp
)
target_compile_features(av_safety_guard PUBLIC cxx_std_20)
target_link_libraries(av_safety_guard PUBLIC av_common)

add_library(av_perception_core STATIC
    ${MPC_UPSTREAM_DIR}/libs/perception_core/road_corridor.cpp
    ${MPC_UPSTREAM_DIR}/libs/perception_core/obstacle_detector.cpp
    ${MPC_UPSTREAM_DIR}/libs/perception_core/yellow_line_detector.cpp
)
target_compile_features(av_perception_core PUBLIC cxx_std_20)
target_link_libraries(av_perception_core PUBLIC av_common)

add_library(av_mpc_core STATIC
    ${MPC_UPSTREAM_DIR}/libs/mpc_core/linearized_mpc_controller.cpp
)
target_compile_features(av_mpc_core PUBLIC cxx_std_20)
target_link_libraries(av_mpc_core PUBLIC av_common av_osqp_static av_perception_core)

add_executable(${PARA_APP_NAME})

Para_Target(${PARA_APP_NAME}
            PARA_GEN_DIR ${PARA_APP_GEN_DIR}
            PARA_LIBS_PRIVATE core exec log com
            OUTPUT_NAME ${PARA_APP_EXECUTABLE}
)

target_compile_features(${PARA_APP_NAME} PRIVATE cxx_std_20)

target_include_directories(${PARA_APP_NAME}
                           PRIVATE
                           ${PARA_APP_GEN_DIR}/include)

target_sources(${PARA_APP_NAME}
               PRIVATE
               vehicle/motion/vehiclestateserviceinterface_common.cpp
               vehicle/control/vehiclecontrolserviceinterface_common.cpp
               perception/perceptionserviceinterface_common.cpp
               mpccontrollerapptype_process/aa/port/rport_vehiclemotion.cpp
               mpccontrollerapptype_process/aa/port/rport_perception.cpp
               mpccontrollerapptype_process/aa/port/pport_vehiclecontrol.cpp
               mpccontrollerapptype_process/aa/mpccontrollerapptype.cpp
               mpc/stub_mpc_controller.cpp
               main.cpp
)

target_link_libraries(${PARA_APP_NAME}
                      PRIVATE
                      av_mpc_core
                      av_safety_guard
                      av_perception_core
                      av_common
)
EOF

echo "=== [4/5] ??ng b? Manifest & Bi?n d?ch C++20 Adaptive AUTOSAR ==="
mkdir -p /opt/para_run/etc/com/someip \
         /opt/para_run/opt/MpcControllerAppType_Process/etc/interface/MpcControllerAppType/AA \
         /opt/para_run/opt/MpcControllerAppType_Process/bin

cp /workspace/CM/manifest/com/someip/CM_RPi5_HPC_ConsumerMapping_PerceptionService_ConsumerInstance.json \
   /opt/para_run/etc/com/someip/CM_RPi5_HPC_ConsumerMapping_PerceptionService_ConsumerInstance.json
sed -i 's/192\.168\.1\.50/192.168.65.6/g' \
   /opt/para_run/etc/com/someip/CM_RPi5_HPC_ConsumerMapping_PerceptionService_ConsumerInstance.json

cp "$APP_DIR/manifest/interface/MpcControllerAppType/AA/RPort_Perception.json" \
   /opt/para_run/opt/MpcControllerAppType_Process/etc/interface/MpcControllerAppType/AA/RPort_Perception.json

cmake -S /workspace -B /workspace/build -DPARA_SDK=/opt/para-sdk
cmake --build /workspace/build -j"$(nproc)"

BUILT_BIN=$(find /workspace/build -type f \( -name "MpcControllerAppType_Process" -o -name "MpcControllerAppType" \) | head -n 1)
if [[ -z "$BUILT_BIN" ]]; then
    echo "[ERROR] Kh?ng t?m th?y binary sau khi build!"
    exit 1
fi
TARGET_BIN=$(ls /opt/para_run/opt/MpcControllerAppType_Process/bin/* | head -n 1)
cp "$BUILT_BIN" "$TARGET_BIN"
chmod +x "$TARGET_BIN"
echo "-> ?? c?i ??t binary m?i: $BUILT_BIN -> $TARGET_BIN"

echo "=== [5/5] N?ng c?p /workspace/carla_someip_bridge.py ==="
cat << 'EOF' > /workspace/carla_someip_bridge.py
#!/usr/bin/env python3
import argparse
import csv
import math
import os
import socket
import struct
import threading
import time
import carla

HOST_IP = "192.168.65.6"
SD_MCAST_IP = "224.244.224.245"
SD_PORT = 30490
RPI_MOTION_PORT = 31000
RPI_PERCEPTION_PORT = 31001
CARLA_PORT = 33000

MAX_WHEEL_ANGLE_RAD = 70.0 * math.pi / 180.0
MAX_ACCELERATION_MS2 = 10.0
MAX_BRAKING_MS2 = -4.1
DEFAULT_ROAD_HALF_WIDTH_M = 1.75
R_CLEARANCE = 1.30


def map_controls(wheel_angle_rad: float, accel_ms2: float, speed_ms: float):
    if speed_ms < 0.8:
        accel_ms2 = min(accel_ms2, 2.5)

    if accel_ms2 <= 0.0:
        throttle = 0.0
        is_turning = abs(wheel_angle_rad) > 0.08
        if is_turning and speed_ms > 0.8 and accel_ms2 >= -0.35:
            brake = 0.0
        elif is_turning and speed_ms > 0.8 and accel_ms2 >= -1.8:
            b = (abs(accel_ms2) - 0.35) / (abs(MAX_BRAKING_MS2) * 2.2)
            brake = min(b, 0.12)
        elif speed_ms < 2.5 and accel_ms2 >= -1.2:
            brake = min(abs(accel_ms2 / MAX_BRAKING_MS2), 0.18)
        else:
            brake = min(abs(accel_ms2 / MAX_BRAKING_MS2), 1.0)
    else:
        throttle = min(accel_ms2 / MAX_ACCELERATION_MS2, 1.0)
        brake = 0.0

    steer = max(-1.0, min(1.0, wheel_angle_rad / MAX_WHEEL_ANGLE_RAD))
    return float(throttle), float(brake), float(steer)


def load_csv_rows(csv_path: str):
    if not csv_path or not os.path.exists(csv_path):
        return []
    with open(csv_path, "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def load_trajectory_csv(csv_path: str):
    waypoints = []
    for row in load_csv_rows(csv_path):
        waypoints.append((
            float(row["x"]),
            float(row["y"]),
            float(row["theta_rad"]),
            float(row["v_m_s"]),
        ))
    return waypoints


def someip_header(svc_id, method_id, payload_len, client_id=0x0000, session_id=1, msg_type=0x02):
    return struct.pack(
        ">HHIHHBBBB",
        svc_id, method_id, 8 + payload_len,
        client_id, session_id, 0x01, 0x01, msg_type, 0x00
    )


def ipv4_endpoint_opt(ip, port):
    return struct.pack(">HBB4sBBH", 0x0009, 0x04, 0x00, socket.inet_aton(ip), 0x00, 0x11, port)


def build_offer_4096(sess):
    flags = 0xC0 if sess == 1 else 0x40
    entry = struct.pack(">BBBBHHB3sI", 0x01, 0x00, 0x00, 0x10, 4096, 1, 1, b"\x00\x00\x05", 0)
    opt = ipv4_endpoint_opt(HOST_IP, CARLA_PORT)
    sd_body = struct.pack(">B3sI", flags, b"\x00\x00\x00", len(entry)) + entry + struct.pack(">I", len(opt)) + opt
    return someip_header(0xFFFF, 0x8100, len(sd_body), session_id=sess) + sd_body


def build_offer_4098(sess):
    flags = 0xC0 if sess == 1 else 0x40
    entry = struct.pack(">BBBBHHB3sI", 0x01, 0x00, 0x00, 0x10, 4098, 1, 1, b"\x00\x00\x05", 0)
    opt = ipv4_endpoint_opt(HOST_IP, CARLA_PORT)
    sd_body = struct.pack(">B3sI", flags, b"\x00\x00\x00", len(entry)) + entry + struct.pack(">I", len(opt)) + opt
    return someip_header(0xFFFF, 0x8100, len(sd_body), session_id=sess) + sd_body


def build_subscribe_4097(sess):
    entry = struct.pack(">BBBBHHB3sBBH", 0x06, 0x00, 0x00, 0x10, 4097, 1, 1, b"\x00\x00\x05", 0x00, 0x00, 1)
    opt = ipv4_endpoint_opt(HOST_IP, CARLA_PORT)
    sd_body = struct.pack(">B3sI", 0x40, b"\x00\x00\x00", len(entry)) + entry + struct.pack(">I", len(opt)) + opt
    return someip_header(0xFFFF, 0x8100, len(sd_body), session_id=sess) + sd_body


def build_subscribe_ack(svc_id, cid, sid, ttl_bytes, eg_id, counter):
    entry = struct.pack(">BBBBHHB3sBBH", 0x07, 0x00, 0x00, 0x00, svc_id, 1, 1, ttl_bytes, 0x00, counter, eg_id)
    sd_body = struct.pack(">B3sI", 0x40, b"\x00\x00\x00", len(entry)) + entry + struct.pack(">I", 0)
    return someip_header(0xFFFF, 0x8100, len(sd_body), client_id=cid, session_id=sid) + sd_body


class CarlaSomeIpBridge:
    def __init__(self, carla_host: str, carla_port: int, traj_path: str,
                 obs_path: str, moving_obs_path: str, with_obstacles: bool, town: str):
        self.waypoints = load_trajectory_csv(traj_path)
        if len(self.waypoints) < 2:
            raise RuntimeError(f"Qu? ??o kh?ng h?p l? t?i {traj_path}")

        self.obs_path = obs_path
        self.moving_obs_path = moving_obs_path
        self.with_obstacles = with_obstacles

        print(f"[CARLA-Bridge] ?ang k?t n?i t?i CARLA Simulator t?i {carla_host}:{carla_port}...")
        self.client = carla.Client(carla_host, carla_port)
        self.client.set_timeout(15.0)
        self.world = self.client.load_world(town) if town else self.client.get_world()
        self.carla_map = self.world.get_map()

        self.original_settings = self.world.get_settings()
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05
        self.world.apply_settings(settings)
        self.world.tick()

        self.ego_vehicle = None
        self.spawned_actors = []
        self.actor_metadata = {}
        self.moving_obstacle_entries = []
        self.corridor_table = []
        self.current_wp_idx = 0

        self.spectator = self.world.get_spectator()
        self.cam_pos = None
        self.cam_yaw = None

        self._precompute_opendrive_corridor()
        self._setup_ego_and_obstacles()

        self.data_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.data_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.data_sock.bind((HOST_IP, CARLA_PORT))
        self.data_sock.settimeout(0.1)

        self.sd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self.sd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sd_sock.bind(("0.0.0.0", SD_PORT))
        mreq = struct.pack("4s4s", socket.inet_aton(SD_MCAST_IP), socket.inet_aton(HOST_IP))
        self.sd_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        self.sd_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(HOST_IP))
        self.sd_sock.settimeout(0.1)

        self.cmd_lock = threading.Lock()
        self.latest_steer_rad = 0.0
        self.latest_accel_ms2 = 0.0
        self.has_cmd = False
        self.running = True

        traj_body = b"".join(struct.pack(">dddd", *wp) for wp in self.waypoints)
        self.traj_payload = struct.pack(">I", len(traj_body)) + traj_body

    def _compute_waypoint_corridor(self, x: float, y: float, theta_rad: float):
        default_min = -DEFAULT_ROAD_HALF_WIDTH_M + R_CLEARANCE
        default_max = DEFAULT_ROAD_HALF_WIDTH_M - R_CLEARANCE
        if self.carla_map is None:
            return default_min, default_max, True

        try:
            loc = carla.Location(x=float(x), y=float(y), z=0.5)
            wp = self.carla_map.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Driving)
            if wp is None:
                return default_min, default_max, True

            nx = -math.sin(theta_rad)
            ny = math.cos(theta_rad)
            dx = wp.transform.location.x - x
            dy = wp.transform.location.y - y
            d_center = nx * dx + ny * dy
            if abs(d_center) <= 0.40:
                d_center = 0.0

            curr_half_w = float(wp.lane_width / 2.0)

            d_right_legal = d_center + curr_half_w
            curr_r = wp
            has_r_solid = False
            found_r_lane = False
            while True:
                rm = curr_r.right_lane_marking
                is_r_solid = rm and rm.type in (
                    carla.LaneMarkingType.Solid,
                    carla.LaneMarkingType.SolidSolid,
                    carla.LaneMarkingType.SolidBroken
                )
                if is_r_solid:
                    has_r_solid = True
                    break
                next_r = curr_r.get_right_lane()
                if (next_r is not None and
                        next_r.lane_type == carla.LaneType.Driving and
                        (next_r.lane_id * wp.lane_id > 0)):
                    d_right_legal += float(next_r.lane_width)
                    curr_r = next_r
                    found_r_lane = True
                else:
                    break

            d_left_legal = d_center - curr_half_w
            is_yellow_solid = False
            has_l_solid = False
            found_l_lane = False
            curr_l = wp
            while True:
                lm = curr_l.left_lane_marking
                is_l_yellow = bool(lm and (lm.color == carla.LaneMarkingColor.Yellow))
                is_l_solid = bool(lm and lm.type in (
                    carla.LaneMarkingType.Solid,
                    carla.LaneMarkingType.SolidSolid,
                    carla.LaneMarkingType.SolidBroken
                ))
                is_l_broken = bool(lm and lm.type in (
                    carla.LaneMarkingType.Broken,
                    carla.LaneMarkingType.BrokenSolid,
                    carla.LaneMarkingType.BrokenBroken
                ))

                next_l = curr_l.get_left_lane()
                if next_l is not None and next_l.lane_type == carla.LaneType.Driving:
                    if next_l.lane_id * wp.lane_id > 0:
                        d_left_legal -= float(next_l.lane_width)
                        curr_l = next_l
                        found_l_lane = True
                    else:
                        if is_l_yellow and is_l_solid:
                            is_yellow_solid = True
                            has_l_solid = True
                            break
                        elif is_l_broken:
                            d_left_legal -= float(next_l.lane_width)
                            found_l_lane = True
                            break
                        else:
                            if is_l_solid:
                                is_yellow_solid = is_l_yellow
                                has_l_solid = True
                            break
                else:
                    if is_l_yellow and is_l_solid:
                        is_yellow_solid = True
                        has_l_solid = True
                    elif is_l_solid:
                        has_l_solid = True
                    break

            if getattr(wp, "is_junction", False):
                if not is_yellow_solid and not has_l_solid and not found_l_lane:
                    d_left_legal = min(d_left_legal, -5.25)
                if not has_r_solid and not found_r_lane:
                    d_right_legal = max(d_right_legal, 4.50)

            road_min = min(d_left_legal + R_CLEARANCE, -0.45)
            road_max = max(d_right_legal - R_CLEARANCE, 0.45)
            if road_min > road_max - 0.5:
                road_min = road_max - 0.5

            return float(road_min), float(road_max), bool(is_yellow_solid)
        except Exception:
            return default_min, default_max, True

    def _precompute_opendrive_corridor(self):
        n = len(self.waypoints)
        raw = [self._compute_waypoint_corridor(wx, wy, wth) for wx, wy, wth, _ in self.waypoints]
        rmin_list = [r[0] for r in raw]
        rmax_list = [r[1] for r in raw]
        yl_list   = [r[2] for r in raw]

        self.corridor_table = []
        for i in range(n):
            lo = max(0, i - 2)
            hi = min(n, i + 3)
            sm_min = sum(rmin_list[lo:hi]) / (hi - lo)
            sm_max = sum(rmax_list[lo:hi]) / (hi - lo)
            self.corridor_table.append((sm_min, sm_max, 1 if yl_list[i] else 0))

        print(f"[CARLA-Bridge] ?? tr?ch xu?t h?nh lang OpenDRIVE cho {n} waypoints.")

    def _query_live_corridor(self, ego_x: float, ego_y: float):
        is_junction = 0
        try:
            wp_ego = self.carla_map.get_waypoint(
                carla.Location(x=float(ego_x), y=float(ego_y), z=0.5),
                project_to_road=True, lane_type=carla.LaneType.Driving
            )
            if wp_ego is not None and getattr(wp_ego, "is_junction", False):
                is_junction = 1
        except Exception:
            pass

        n = len(self.waypoints)
        if n == 0:
            return -0.45, 3.90, 1, is_junction

        lo = max(0, self.current_wp_idx - 30)
        hi = min(n, self.current_wp_idx + 120)
        best_idx = lo
        best_d2 = float("inf")
        for i in range(lo, hi):
            wx, wy, _, _ = self.waypoints[i]
            d2 = (wx - ego_x) ** 2 + (wy - ego_y) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i

        if best_d2 > 100.0:
            for i, (wx, wy, _, _) in enumerate(self.waypoints):
                d2 = (wx - ego_x) ** 2 + (wy - ego_y) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_idx = i

        self.current_wp_idx = best_idx
        rmin, rmax, yl_int = self.corridor_table[best_idx]
        return float(rmin), float(rmax), int(yl_int), int(is_junction)

    def _setup_ego_and_obstacles(self):
        for v in self.world.get_actors().filter("*vehicle*"):
            if v.is_alive:
                v.destroy()
        self.world.tick()

        bp_lib = self.world.get_blueprint_library()
        x0, y0, th0, _ = self.waypoints[0]
        wp = self.carla_map.get_waypoint(
            carla.Location(x=x0, y=y0, z=0.0), project_to_road=True, lane_type=carla.LaneType.Any
        )
        z0 = (wp.transform.location.z + 0.4) if wp else 0.5
        yaw_deg = math.degrees(th0)

        ego_bp = bp_lib.filter("vehicle.tesla.model3")[0]
        tf = carla.Transform(carla.Location(x=x0, y=y0, z=z0), carla.Rotation(yaw=yaw_deg))
        self.ego_vehicle = self.world.spawn_actor(ego_bp, tf)
        self.ego_vehicle.set_autopilot(False)
        self.spawned_actors.append(self.ego_vehicle)

        static_count = 0
        if self.with_obstacles:
            obs_bp = bp_lib.filter("vehicle.toyota.prius")[0]
            for ob in load_csv_rows(self.obs_path):
                ox, oy = float(ob["x"]), float(ob["y"])
                best_i = min(
                    range(len(self.waypoints)),
                    key=lambda i: (self.waypoints[i][0] - ox) ** 2 + (self.waypoints[i][1] - oy) ** 2
                )
                oyaw = math.degrees(self.waypoints[best_i][2])
                owp = self.carla_map.get_waypoint(
                    carla.Location(x=ox, y=oy, z=0.0), project_to_road=True, lane_type=carla.LaneType.Any
                )
                oz = (owp.transform.location.z + 0.35) if owp else 0.5
                otf = carla.Transform(carla.Location(x=ox, y=oy, z=oz), carla.Rotation(yaw=oyaw))
                act = self.world.try_spawn_actor(obs_bp, otf)
                if act is not None:
                    act.apply_control(carla.VehicleControl(hand_brake=True, throttle=0.0, brake=1.0))
                    self.spawned_actors.append(act)
                    bb = act.bounding_box.extent
                    self.actor_metadata[act.id] = {
                        "extent_x": max(float(bb.x), 0.4),
                        "extent_y": max(float(bb.y), 0.4),
                        "is_vehicle": 1,
                        "vx": 0.0,
                        "vy": 0.0,
                    }
                    static_count += 1

        moving_count = 0
        if self.with_obstacles:
            m_bp = bp_lib.filter("vehicle.toyota.prius")[0]
            groups = {}
            for row in load_csv_rows(self.moving_obs_path):
                groups.setdefault(int(row["obstacle_id"]), []).append(row)

            for _, wps in groups.items():
                wps.sort(key=lambda r: int(r["wp_index"]))
                if len(wps) < 2:
                    continue
                path_xy = [(float(w["x"]), float(w["y"])) for w in wps]
                mwp = self.carla_map.get_waypoint(
                    carla.Location(x=path_xy[0][0], y=path_xy[0][1], z=0.0),
                    project_to_road=True, lane_type=carla.LaneType.Any
                )
                mz = (mwp.transform.location.z + 0.4) if mwp else 0.5
                init_yaw = math.degrees(math.atan2(path_xy[1][1] - path_xy[0][1], path_xy[1][0] - path_xy[0][0]))
                mtf = carla.Transform(carla.Location(x=path_xy[0][0], y=path_xy[0][1], z=mz), carla.Rotation(yaw=init_yaw))
                m_act = self.world.try_spawn_actor(m_bp, mtf)
                if m_act is not None:
                    try:
                        m_act.set_autopilot(False)
                        m_act.set_simulate_physics(False)
                    except Exception:
                        pass
                    self.spawned_actors.append(m_act)
                    bb = m_act.bounding_box.extent
                    self.actor_metadata[m_act.id] = {
                        "extent_x": max(float(bb.x), 0.4),
                        "extent_y": max(float(bb.y), 0.4),
                        "is_vehicle": 1,
                        "vx": 0.0,
                        "vy": 0.0,
                    }
                    s_accum = [0.0]
                    for k in range(1, len(path_xy)):
                        s_accum.append(s_accum[-1] + math.hypot(
                            path_xy[k][0] - path_xy[k - 1][0], path_xy[k][1] - path_xy[k - 1][1]
                        ))
                    self.moving_obstacle_entries.append({
                        "actor": m_act,
                        "path_xy": path_xy,
                        "s_accum": s_accum,
                        "total_s": s_accum[-1],
                        "current_s": 0.0,
                        "speed_ms": float(wps[0].get("speed_ms", 9.0)),
                        "road_z": mz,
                        "finished": False,
                    })
                    moving_count += 1

        self.world.tick()
        print(f"[CARLA-Bridge] ?? t?o Ego + {static_count} v?t c?n t?nh + {moving_count} v?t c?n di ??ng.")

        debug = self.world.debug
        for i in range(0, len(self.waypoints), 8):
            wx, wy, _, _ = self.waypoints[i]
            wwp = self.carla_map.get_waypoint(
                carla.Location(x=wx, y=wy, z=0.0), project_to_road=True, lane_type=carla.LaneType.Any
            )
            wz = (wwp.transform.location.z + 0.25) if wwp else z0
            debug.draw_point(carla.Location(x=wx, y=wy, z=wz), size=0.08, color=carla.Color(0, 255, 0), life_time=300.0)

    def _step_moving_obstacles(self, dt: float):
        for entry in self.moving_obstacle_entries:
            act = entry["actor"]
            if act is None or not act.is_alive or entry["finished"]:
                continue
            entry["current_s"] += entry["speed_ms"] * dt
            if entry["current_s"] >= entry["total_s"]:
                entry["current_s"] = entry["total_s"]
                entry["finished"] = True
                self.actor_metadata[act.id]["vx"] = 0.0
                self.actor_metadata[act.id]["vy"] = 0.0
                continue

            s_q = entry["current_s"]
            s_acc = entry["s_accum"]
            pts = entry["path_xy"]
            seg = 0
            while seg + 1 < len(s_acc) - 1 and s_acc[seg + 1] < s_q:
                seg += 1
            ds = max(s_acc[seg + 1] - s_acc[seg], 1e-6)
            alpha = (s_q - s_acc[seg]) / ds
            nx = pts[seg][0] + alpha * (pts[seg + 1][0] - pts[seg][0])
            ny = pts[seg][1] + alpha * (pts[seg + 1][1] - pts[seg][1])
            yaw_rad = math.atan2(pts[seg + 1][1] - pts[seg][1], pts[seg + 1][0] - pts[seg][0])
            act.set_transform(carla.Transform(
                carla.Location(x=nx, y=ny, z=entry["road_z"]),
                carla.Rotation(yaw=math.degrees(yaw_rad))
            ))
            self.actor_metadata[act.id]["vx"] = entry["speed_ms"] * math.cos(yaw_rad)
            self.actor_metadata[act.id]["vy"] = entry["speed_ms"] * math.sin(yaw_rad)

    def _update_smooth_camera(self, tf, yaw_rad: float):
        if self.spectator is None:
            return
        target_x = tf.location.x - 7.5 * math.cos(yaw_rad)
        target_y = tf.location.y - 7.5 * math.sin(yaw_rad)
        target_z = tf.location.z + 3.4
        target_yaw = tf.rotation.yaw

        if self.cam_pos is None:
            self.cam_pos = [target_x, target_y, target_z]
            self.cam_yaw = target_yaw
        else:
            alpha = 0.65
            self.cam_pos[0] += alpha * (target_x - self.cam_pos[0])
            self.cam_pos[1] += alpha * (target_y - self.cam_pos[1])
            self.cam_pos[2] += alpha * (target_z - self.cam_pos[2])
            dyaw = (target_yaw - self.cam_yaw + 180.0) % 360.0 - 180.0
            self.cam_yaw += alpha * dyaw

        self.spectator.set_transform(carla.Transform(
            carla.Location(x=self.cam_pos[0], y=self.cam_pos[1], z=self.cam_pos[2]),
            carla.Rotation(pitch=-15.0, yaw=self.cam_yaw, roll=0.0)
        ))

    def _handle_sd_packet(self, pkt, addr):
        if len(pkt) < 16:
            return
        svc_id, evt_id, _, cid, sid, _, _, _, _ = struct.unpack(">HHIHHBBBB", pkt[:16])
        payload = pkt[16:]
        if svc_id == 0xFFFF and evt_id == 0x8100 and len(payload) >= 24:
            entries_len = struct.unpack(">I", payload[4:8])[0]
            offset = 8
            while offset + 16 <= 8 + entries_len:
                etype, _, _, _, esvc, _, _, ttl_b, _, cnt, eg_id = struct.unpack(
                    ">BBBBHHB3sBBH", payload[offset:offset + 16]
                )
                if etype == 0x06 and esvc in (4096, 4098):
                    ack = build_subscribe_ack(esvc, cid, sid, ttl_b, eg_id, cnt)
                    self.sd_sock.sendto(ack, addr)
                offset += 16

    def _listen_sd(self):
        while self.running:
            try:
                pkt, addr = self.sd_sock.recvfrom(4096)
                self._handle_sd_packet(pkt, addr)
            except socket.timeout:
                continue

    def _listen_data(self):
        while self.running:
            try:
                pkt, addr = self.data_sock.recvfrom(4096)
                if len(pkt) < 16:
                    continue
                svc_id, evt_id, _, _, _, _, _, _, _ = struct.unpack(">HHIHHBBBB", pkt[:16])
                payload = pkt[16:]
                if svc_id == 0xFFFF and evt_id == 0x8100:
                    self._handle_sd_packet(pkt, addr)
                elif svc_id == 4097 and evt_id == 0x8001 and len(payload) >= 8:
                    steer_rad, accel_ms2 = struct.unpack(">ff", payload[:8])
                    with self.cmd_lock:
                        self.latest_steer_rad = steer_rad
                        self.latest_accel_ms2 = accel_ms2
                        self.has_cmd = True
            except socket.timeout:
                continue

    def run(self):
        threading.Thread(target=self._listen_sd, daemon=True).start()
        threading.Thread(target=self._listen_data, daemon=True).start()
        print("[CARLA-Bridge] ?ang ch?y ??ng b? 20 Hz (Motion 4096 + Control 4097 + Perception 4098)...")

        sd_session = 1
        data_session = 1
        tick = 0

        try:
            while self.running:
                t0 = time.monotonic()

                if tick % 20 == 0:
                    for builder in (build_offer_4096, build_offer_4098, build_subscribe_4097):
                        self.sd_sock.sendto(builder(sd_session), (SD_MCAST_IP, SD_PORT))
                        sd_session = (sd_session % 65535) + 1

                if tick % 40 == 0:
                    pkt_traj = someip_header(
                        4096, 0x8002, len(self.traj_payload), client_id=0xA001, session_id=data_session
                    ) + self.traj_payload
                    self.data_sock.sendto(pkt_traj, (HOST_IP, RPI_MOTION_PORT))
                    data_session = (data_session % 65535) + 1

                self._step_moving_obstacles(0.05)

                tf = self.ego_vehicle.get_transform()
                vel = self.ego_vehicle.get_velocity()
                x = float(tf.location.x)
                y = float(tf.location.y)
                yaw = math.radians(float(tf.rotation.yaw))
                v = math.hypot(float(vel.x), float(vel.y))

                state_payload = struct.pack(">dddd", x, y, yaw, v)
                pkt_state = someip_header(
                    4096, 0x8001, len(state_payload), client_id=0xA001, session_id=data_session
                ) + state_payload
                self.data_sock.sendto(pkt_state, (HOST_IP, RPI_MOTION_PORT))
                data_session = (data_session % 65535) + 1

                rmin, rmax, yl_int, is_junc = self._query_live_corridor(x, y)
                cor_payload = struct.pack(">ddBB", rmin, rmax, yl_int, is_junc)
                pkt_cor = someip_header(
                    4098, 0x8002, len(cor_payload), client_id=0xA002, session_id=data_session
                ) + cor_payload
                self.data_sock.sendto(pkt_cor, (HOST_IP, RPI_PERCEPTION_PORT))
                data_session = (data_session % 65535) + 1

                obs_chunks = []
                for act in self.spawned_actors:
                    if act.id == self.ego_vehicle.id or not act.is_alive:
                        continue
                    atf = act.get_transform()
                    avel = act.get_velocity()
                    if math.hypot(atf.location.x - x, atf.location.y - y) < 38.0:
                        meta = self.actor_metadata.get(act.id, {})
                        vx_a = float(avel.x) if math.hypot(avel.x, avel.y) > 0.05 else meta.get("vx", 0.0)
                        vy_a = float(avel.y) if math.hypot(avel.x, avel.y) > 0.05 else meta.get("vy", 0.0)
                        obs_chunks.append(struct.pack(
                            ">iddddddddB",
                            int(act.id),
                            float(atf.location.x),
                            float(atf.location.y),
                            float(atf.location.z),
                            math.radians(float(atf.rotation.yaw)),
                            float(meta.get("extent_x", 2.4)),
                            float(meta.get("extent_y", 1.0)),
                            float(vx_a),
                            float(vy_a),
                            int(meta.get("is_vehicle", 1)),
                        ))
                obs_body = b"".join(obs_chunks)
                obs_payload = struct.pack(">I", len(obs_body)) + obs_body
                pkt_obs = someip_header(
                    4098, 0x8001, len(obs_payload), client_id=0xA002, session_id=data_session
                ) + obs_payload
                self.data_sock.sendto(pkt_obs, (HOST_IP, RPI_PERCEPTION_PORT))
                data_session = (data_session % 65535) + 1

                with self.cmd_lock:
                    steer_rad = self.latest_steer_rad
                    accel_ms2 = self.latest_accel_ms2
                    ready = self.has_cmd

                if ready:
                    thr, brk, steer_norm = map_controls(steer_rad, accel_ms2, v)
                    self.ego_vehicle.apply_control(carla.VehicleControl(throttle=thr, brake=brk, steer=steer_norm))

                self._update_smooth_camera(tf, yaw)
                self.world.tick()

                if tick % 20 == 0:
                    print(
                        f"[CARLA-Bridge] pos=({x:6.2f}, {y:6.2f}) v={v:4.2f} m/s | "
                        f"obs={len(obs_chunks)} road=[{rmin:+.2f},{rmax:+.2f}] yl={yl_int} | "
                        f"MPC_cmd=(steer={steer_rad:+.4f} rad, accel={accel_ms2:+.3f} m/s^2)"
                    )

                tick += 1
                elapsed = time.monotonic() - t0
                if elapsed < 0.05:
                    time.sleep(0.05 - elapsed)
        except KeyboardInterrupt:
            print("\n[CARLA-Bridge] ?ang d?ng m? ph?ng...")
        finally:
            self.running = False
            try:
                self.world.apply_settings(self.original_settings)
            except Exception:
                pass
            for act in reversed(self.spawned_actors):
                if act is not None and act.is_alive:
                    try:
                        act.destroy()
                    except Exception:
                        pass
            self.data_sock.close()
            self.sd_sock.close()
            print("[CARLA-Bridge] ?? d?n d?p xong.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="host.docker.internal")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--town", default="")
    parser.add_argument("--traj", default="/workspace/mpc_upstream/configs/trajectories/reference_trajectory.csv")
    parser.add_argument("--obstacles", default="/workspace/mpc_upstream/configs/trajectories/obstacles.csv")
    parser.add_argument("--moving-obstacles", default="/workspace/mpc_upstream/configs/trajectories/moving_obstacles.csv")
    parser.add_argument("--no-obstacles", action="store_true")
    args = parser.parse_args()

    bridge = CarlaSomeIpBridge(
        args.host, args.port, args.traj,
        args.obstacles, args.moving_obstacles,
        not args.no_obstacles, args.town
    )
    bridge.run()
EOF
chmod +x /workspace/carla_someip_bridge.py

echo "=== HO?N T?T TO?N B? 5 B??C! ==="
