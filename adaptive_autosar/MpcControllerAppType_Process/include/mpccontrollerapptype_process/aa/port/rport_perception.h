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
