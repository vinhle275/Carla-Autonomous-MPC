#include "mpccontrollerapptype_process/aa/port/pport_vehiclecontrol.h"

namespace mpccontrollerapptype_process {
namespace aa {
namespace port {

PPort_VehicleControl::PPort_VehicleControl()
    : m_logger(ara::log::CreateLogger("MPC_", "PPORT", ara::log::LogLevel::kDebug))
{
}

PPort_VehicleControl::~PPort_VehicleControl()
{
    Terminate();
}

void PPort_VehicleControl::Start()
{
    ara::core::InstanceSpecifier specifier{"MpcControllerAppType/AA/PPort_VehicleControl"};
    m_skeleton = std::make_unique<vehicle::control::skeleton::VehicleControlServiceInterfaceSkeleton>(specifier);

    auto offer = m_skeleton->OfferService();
    if (offer.HasValue())
    {
        m_offering = true;
        m_logger.LogInfo() << "[PPort_VehicleControl] OfferService complete (ServiceId=4097, UDP=32000)";
    }
    else
    {
        m_offering = false;
        m_logger.LogError() << "[PPort_VehicleControl] OfferService failed: " << offer.Error().Message();
    }
}

void PPort_VehicleControl::Terminate()
{
    if (m_skeleton && m_offering)
    {
        m_skeleton->StopOfferService();
        m_offering = false;
        m_logger.LogInfo() << "[PPort_VehicleControl] StopOfferService complete";
    }
}

void PPort_VehicleControl::SendControlCommand(const VehicleControlCmd& cmd)
{
    if (!m_offering || !m_skeleton) return;

    auto res = m_skeleton->ControlCommandEvent.Send(cmd);
    if (!res.HasValue())
    {
        m_logger.LogWarn() << "[PPort_VehicleControl] Send ControlCommandEvent failed: " << res.Error().Message();
    }
}

} // namespace port
} // namespace aa
} // namespace mpccontrollerapptype_process
