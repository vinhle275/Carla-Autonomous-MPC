#ifndef MPC_STUB_MPC_CONTROLLER_H
#define MPC_STUB_MPC_CONTROLLER_H

#include "impl_type_obstacleactorlist.h"
#include "impl_type_roadcorridorstate.h"
#include "impl_type_trajectorylist.h"
#include "impl_type_trajectorypoint.h"
#include "impl_type_vehiclecontrolcmd.h"
#include <chrono>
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
    bool IsWatchdogTripped() const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;

    mutable std::mutex m_mutex;
    TrajectoryPoint m_currentState{};
    TrajectoryList m_referenceTrajectory{};
    TrajectoryList m_pendingTrajectory{};
    ObstacleActorList m_latestObstacles{};
    RoadCorridorState m_latestCorridor{};

    bool m_hasState{false};
    bool m_hasTrajectory{false};
    bool m_hasPendingTrajectory{false};
    bool m_hasLiveCorridor{false};
    std::chrono::steady_clock::time_point m_lastStateRxClock{};
    double m_poseTimeoutMs{200.0};

    std::uint64_t m_stepCounter{0};
    double m_lastSolveTimeMs{0.0};
    bool m_lastSolveSuccess{false};
    std::size_t m_lastObstacleCount{0};
    double m_lastYellowDistanceM{1.75};
    bool m_lastEmergency{false};
    bool m_lastRoadblock{false};
    bool m_lastWatchdogTripped{false};
};

} // namespace mpc

#endif
