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
