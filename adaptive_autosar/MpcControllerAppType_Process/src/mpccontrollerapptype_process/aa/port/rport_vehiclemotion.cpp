#include "mpccontrollerapptype_process/aa/port/rport_vehiclemotion.h"

namespace mpccontrollerapptype_process {
namespace aa {
namespace port {

RPort_VehicleMotion::RPort_VehicleMotion()
    : m_logger(ara::log::CreateLogger("MPC_", "RPORT", ara::log::LogLevel::kDebug))
{
}

RPort_VehicleMotion::~RPort_VehicleMotion()
{
    Terminate();
}

void RPort_VehicleMotion::RegisterVehicleStateHandler(VehicleStateCallback cb)
{
    m_stateCallback = std::move(cb);
}

void RPort_VehicleMotion::RegisterTrajectoryHandler(TrajectoryCallback cb)
{
    m_trajectoryCallback = std::move(cb);
}

void RPort_VehicleMotion::Start()
{
    m_logger.LogInfo() << "[RPort_VehicleMotion] Starting StartFindService (ServiceId=4096)...";
    ara::core::InstanceSpecifier specifier{"MpcControllerAppType/AA/RPort_VehicleMotion"};

    auto handler = [this](ara::com::ServiceHandleContainer<vehicle::motion::proxy::VehicleStateServiceInterfaceProxy::HandleType> handles,
                          ara::com::FindServiceHandle findHandle) {
        this->Find(handles, findHandle);
    };

    auto res = vehicle::motion::proxy::VehicleStateServiceInterfaceProxy::StartFindService(handler, specifier);
    if (!res.HasValue())
    {
        m_logger.LogError() << "[RPort_VehicleMotion] StartFindService failed: " << res.Error().Message();
    }
    m_running = true;
}

void RPort_VehicleMotion::Terminate()
{
    m_running = false;
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_proxy)
    {
        m_proxy->VehicleStateEvent.Unsubscribe();
        m_proxy->TrajectoryEvent.Unsubscribe();
        if (m_findHandle)
        {
            m_proxy->StopFindService(*m_findHandle);
        }
        m_proxy.reset();
        m_found = false;
    }
}

void RPort_VehicleMotion::Find(
    ara::com::ServiceHandleContainer<vehicle::motion::proxy::VehicleStateServiceInterfaceProxy::HandleType> handles,
    ara::com::FindServiceHandle findHandle)
{
    if (handles.empty()) return;

    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_proxy) return;

    for (const auto& handle : handles)
    {
        if (handle.GetServiceHandle().serviceId == 4096)
        {
            m_logger.LogInfo() << "[RPort_VehicleMotion] Found ServiceId=4096 InstanceId=" << handle.GetServiceHandle().instanceId;
            m_proxy = std::make_unique<vehicle::motion::proxy::VehicleStateServiceInterfaceProxy>(handle);
            m_findHandle = std::make_unique<ara::com::FindServiceHandle>(findHandle);
            m_found = true;
            SubscribeEvents();
            break;
        }
    }
}

void RPort_VehicleMotion::SubscribeEvents()
{
    if (!m_proxy) return;

    auto subState = m_proxy->VehicleStateEvent.Subscribe(10);
    if (subState.HasValue())
    {
        m_logger.LogInfo() << "[RPort_VehicleMotion] Subscribed to VehicleStateEvent (EventId=1)";
        m_proxy->VehicleStateEvent.SetReceiveHandler([this]() { this->PollEvents(); });
    }

    auto subTraj = m_proxy->TrajectoryEvent.Subscribe(5);
    if (subTraj.HasValue())
    {
        m_logger.LogInfo() << "[RPort_VehicleMotion] Subscribed to TrajectoryEvent (EventId=2)";
        m_proxy->TrajectoryEvent.SetReceiveHandler([this]() { this->PollEvents(); });
    }
}

void RPort_VehicleMotion::PollEvents()
{
    if (!m_running || !m_found) return;

    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_proxy) return;

    if (m_proxy->VehicleStateEvent.GetSubscriptionState() == ara::com::SubscriptionState::kSubscribed)
    {
        auto r1 = m_proxy->VehicleStateEvent.GetNewSamples([this](auto samplePtr) {
            if (m_stateCallback && samplePtr) m_stateCallback(*samplePtr);
        });
        if (!r1.HasValue())
        {
            m_logger.LogWarn() << "[RPort_VehicleMotion] VehicleStateEvent GetNewSamples err: " << r1.Error().Message();
        }
    }

    if (m_proxy->TrajectoryEvent.GetSubscriptionState() == ara::com::SubscriptionState::kSubscribed)
    {
        auto r2 = m_proxy->TrajectoryEvent.GetNewSamples([this](auto samplePtr) {
            if (m_trajectoryCallback && samplePtr) m_trajectoryCallback(*samplePtr);
        });
        if (!r2.HasValue())
        {
            m_logger.LogWarn() << "[RPort_VehicleMotion] TrajectoryEvent GetNewSamples err: " << r2.Error().Message();
        }
    }
}

} // namespace port
} // namespace aa
} // namespace mpccontrollerapptype_process
