#ifndef MPC_RPORT_VEHICLEMOTION_H
#define MPC_RPORT_VEHICLEMOTION_H

#include "ara/log/logger.h"
#include "vehicle/motion/vehiclestateserviceinterface_proxy.h"
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>

namespace mpccontrollerapptype_process {
namespace aa {
namespace port {

class RPort_VehicleMotion
{
public:
    using VehicleStateCallback = std::function<void(const TrajectoryPoint&)>;
    using TrajectoryCallback   = std::function<void(const TrajectoryList&)>;

    RPort_VehicleMotion();
    ~RPort_VehicleMotion();

    void Start();
    void Terminate();

    void RegisterVehicleStateHandler(VehicleStateCallback cb);
    void RegisterTrajectoryHandler(TrajectoryCallback cb);

    void PollEvents();
    bool IsConnected() const { return m_found.load(); }

private:
    void Find(ara::com::ServiceHandleContainer<vehicle::motion::proxy::VehicleStateServiceInterfaceProxy::HandleType> handles,
              ara::com::FindServiceHandle findHandle);
    void SubscribeEvents();

private:
    ara::log::Logger& m_logger;
    std::atomic_bool m_running{false};
    std::atomic_bool m_found{false};
    std::mutex m_mutex;

    std::unique_ptr<vehicle::motion::proxy::VehicleStateServiceInterfaceProxy> m_proxy;
    std::unique_ptr<ara::com::FindServiceHandle> m_findHandle;

    VehicleStateCallback m_stateCallback;
    TrajectoryCallback m_trajectoryCallback;
};

} // namespace port
} // namespace aa
} // namespace mpccontrollerapptype_process

#endif
