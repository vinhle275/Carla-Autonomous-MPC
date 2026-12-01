#ifndef PARA_COM_GEN_VEHICLE_MOTION_VEHICLESTATESERVICEINTERFACE_PROXY_H
#define PARA_COM_GEN_VEHICLE_MOTION_VEHICLESTATESERVICEINTERFACE_PROXY_H

#include "para/com/proxy/event.h"
#include "para/com/proxy/proxy.h"
#include "vehicle/motion/vehiclestateserviceinterface_common.h"

namespace vehicle {
namespace motion {
namespace proxy {

namespace events {
using VehicleStateEvent = ::para::com::proxy::Event<::TrajectoryPoint>;
using TrajectoryEvent = ::para::com::proxy::Event<::TrajectoryList>;
} // namespace events

class VehicleStateServiceInterfaceProxy
    : public common::VehicleStateServiceInterface
    , public ::para::com::proxy::Proxy
{
public:
    explicit VehicleStateServiceInterfaceProxy(const HandleType& handle)
        : Proxy(handle)
        , VehicleStateEvent(handle, 117016197, {}, mInterface)
        , TrajectoryEvent(handle, 223625929, {}, mInterface)
    {
    }

    static ara::core::Result<VehicleStateServiceInterfaceProxy> Create(const HandleType& handle) noexcept
    {
        try
        {
            return VehicleStateServiceInterfaceProxy{handle};
        }
        catch (const ara::com::ComException& e)
        {
            return ara::core::Result<VehicleStateServiceInterfaceProxy>(e.Error());
        }
    }

public:
    events::VehicleStateEvent VehicleStateEvent;
    events::TrajectoryEvent TrajectoryEvent;
};

} // namespace proxy
} // namespace motion
} // namespace vehicle

#endif
