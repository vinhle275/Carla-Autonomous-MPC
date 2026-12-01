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
