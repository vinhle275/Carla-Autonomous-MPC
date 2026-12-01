#ifndef PARA_COM_GEN_PERCEPTION_PERCEPTIONSERVICEINTERFACE_PROXY_H
#define PARA_COM_GEN_PERCEPTION_PERCEPTIONSERVICEINTERFACE_PROXY_H

#include "para/com/proxy/event.h"
#include "para/com/proxy/proxy.h"
#include "perception/perceptionserviceinterface_common.h"

namespace perception {
namespace proxy {

namespace events {
using ObstaclesEvent = ::para::com::proxy::Event<::ObstacleActorList>;
using CorridorEvent  = ::para::com::proxy::Event<::RoadCorridorState>;
} // namespace events

class PerceptionServiceInterfaceProxy
    : public common::PerceptionServiceInterface
    , public ::para::com::proxy::Proxy
{
public:
    explicit PerceptionServiceInterfaceProxy(const HandleType& handle)
        : Proxy(handle)
        , ObstaclesEvent(handle, -601026149, {}, mInterface)
        , CorridorEvent(handle, -1863446609, {}, mInterface)
    {
    }

    static ara::core::Result<PerceptionServiceInterfaceProxy> Create(const HandleType& handle) noexcept
    {
        try
        {
            return PerceptionServiceInterfaceProxy{handle};
        }
        catch (const ara::com::ComException& e)
        {
            return ara::core::Result<PerceptionServiceInterfaceProxy>(e.Error());
        }
    }

public:
    events::ObstaclesEvent ObstaclesEvent;
    events::CorridorEvent CorridorEvent;
};

} // namespace proxy
} // namespace perception

#endif
