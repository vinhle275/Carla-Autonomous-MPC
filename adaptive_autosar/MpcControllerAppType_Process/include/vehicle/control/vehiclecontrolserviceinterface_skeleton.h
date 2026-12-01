#ifndef PARA_COM_GEN_VEHICLE_CONTROL_VEHICLECONTROLSERVICEINTERFACE_SKELETON_H
#define PARA_COM_GEN_VEHICLE_CONTROL_VEHICLECONTROLSERVICEINTERFACE_SKELETON_H

#include "para/com/skeleton/event.h"
#include "para/com/skeleton/skeleton.h"
#include "vehicle/control/vehiclecontrolserviceinterface_common.h"

namespace vehicle {
namespace control {
namespace skeleton {

namespace events {
using ControlCommandEvent = ::para::com::skeleton::Event<::VehicleControlCmd>;
} // namespace events

class VehicleControlServiceInterfaceSkeleton
    : public common::VehicleControlServiceInterface
    , public ::para::com::skeleton::Skeleton
{
public:
    explicit VehicleControlServiceInterfaceSkeleton(
        ara::core::InstanceSpecifier instanceSpec,
        ara::com::MethodCallProcessingMode mode = ara::com::MethodCallProcessingMode::kEvent)
        : Skeleton(instanceSpec, mode)
        , ControlCommandEvent(-963117528, {}, mInterface)
    {
    }

public:
    events::ControlCommandEvent ControlCommandEvent;
};

} // namespace skeleton
} // namespace control
} // namespace vehicle

#endif
