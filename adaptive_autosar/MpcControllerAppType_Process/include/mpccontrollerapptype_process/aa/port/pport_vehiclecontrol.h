#ifndef MPC_PPORT_VEHICLECONTROL_H
#define MPC_PPORT_VEHICLECONTROL_H

#include "ara/log/logger.h"
#include "vehicle/control/vehiclecontrolserviceinterface_skeleton.h"
#include <atomic>
#include <memory>

namespace mpccontrollerapptype_process {
namespace aa {
namespace port {

class PPort_VehicleControl
{
public:
    PPort_VehicleControl();
    ~PPort_VehicleControl();

    void Start();
    void Terminate();
    void SendControlCommand(const VehicleControlCmd& cmd);

private:
    ara::log::Logger& m_logger;
    std::atomic_bool m_offering{false};
    std::unique_ptr<vehicle::control::skeleton::VehicleControlServiceInterfaceSkeleton> m_skeleton;
};

} // namespace port
} // namespace aa
} // namespace mpccontrollerapptype_process

#endif
