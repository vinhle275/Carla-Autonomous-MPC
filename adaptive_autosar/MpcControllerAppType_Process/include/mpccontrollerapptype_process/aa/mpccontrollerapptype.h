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
