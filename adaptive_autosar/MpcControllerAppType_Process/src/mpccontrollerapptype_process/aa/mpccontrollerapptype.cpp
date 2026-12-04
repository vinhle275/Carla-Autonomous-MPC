#include "mpccontrollerapptype_process/aa/mpccontrollerapptype.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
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
    double loop_hz = 20.0;
    if (const char* env_hz = std::getenv("MPC_LOOP_HZ")) {
        if (env_hz[0] != '\0') {
            try {
                loop_hz = std::clamp(std::stod(env_hz), 5.0, 100.0);
            } catch (...) {
                loop_hz = 20.0;
            }
        }
    }
    m_logger.LogInfo() << "MpcControllerAppType::Run (" << loop_hz
                       << "Hz QP-MPC + ObstacleAvoidance + YellowShield started)";
    m_running = true;
    ControlLoop();
}

void MpcControllerAppType::ControlLoop()
{
    double loop_hz = 20.0;
    if (const char* env_hz = std::getenv("MPC_LOOP_HZ")) {
        if (env_hz[0] != '\0') {
            try {
                loop_hz = std::clamp(std::stod(env_hz), 5.0, 100.0);
            } catch (...) {
                loop_hz = 20.0;
            }
        }
    }
    const auto loop_period = std::chrono::microseconds(
        static_cast<std::int64_t>(std::llround(1e6 / loop_hz)));
    const double period_ms = 1000.0 / loop_hz;
    const double rt_warn_ms = 0.8 * period_ms;
    const std::uint64_t log_every_ticks = static_cast<std::uint64_t>(std::max<long long>(1LL, std::llround(loop_hz)));

    std::uint64_t tick = 0;
    bool prev_wd_tripped = false;

    while (m_running)
    {
        const auto t_cycle_start = std::chrono::steady_clock::now();

        m_rportVehicleMotion->PollEvents();
        m_rportPerception->PollEvents();

        VehicleControlCmd cmd = m_mpcController.ComputeControlCommand();
        m_pportVehicleControl->SendControlCommand(cmd);

        const bool wd_tripped = m_mpcController.IsWatchdogTripped();
        if (wd_tripped && !prev_wd_tripped)
        {
            m_logger.LogWarn() << "[WATCHDOG] VehicleStateEvent timeout — fail-safe brake active";
        }
        prev_wd_tripped = wd_tripped;

        const double solve_ms = m_mpcController.GetLastSolveTimeMs();
        if (solve_ms > rt_warn_ms)
        {
            m_logger.LogWarn() << "[RT-BUDGET WARNING] MPC solve_ms=" << solve_ms
                               << " ms (budget=" << period_ms << " ms)";
        }

        if (++tick % log_every_ticks == 0)
        {
            m_logger.LogInfo() << "[TX QP-MPC] motion=" << m_rportVehicleMotion->IsConnected()
                               << " perc=" << m_rportPerception->IsConnected()
                               << " obs=" << m_mpcController.GetDetectedObstacleCount()
                               << " d_yl=" << m_mpcController.GetYellowLineDistanceM()
                               << " emg=" << m_mpcController.IsEmergencyBrakeActive()
                               << " rb=" << m_mpcController.IsRoadblockActive()
                               << " wd=" << wd_tripped
                               << " solve_ms=" << solve_ms
                               << " steer=" << cmd.steering_angle
                               << " accel=" << cmd.acceleration;
        }

        const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t_cycle_start);
        if (elapsed < loop_period)
        {
            std::this_thread::sleep_for(loop_period - elapsed);
        }
    }
}

} // namespace aa
} // namespace mpccontrollerapptype_process
