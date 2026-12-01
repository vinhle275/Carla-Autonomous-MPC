#ifndef PARA_COM_GEN_VEHICLE_CONTROL_VEHICLECONTROLSERVICEINTERFACE_COMMON_H
#define PARA_COM_GEN_VEHICLE_CONTROL_VEHICLECONTROLSERVICEINTERFACE_COMMON_H

#include "ara/com/com_fwd.h"
#include "impl_type_vehiclecontrolcmd.h"
#include <cstdint>

namespace vehicle {
namespace control {
namespace common {

class VehicleControlServiceInterface
{
public:
    std::uint32_t serviceContractVersionMajor = 1;
    std::uint32_t serviceContractVersionMinor = 0;
    static const ara::com::ServiceIdentifierType serviceIdentifier;
    static const ara::com::ServiceVersionType serviceVersion;
};

} // namespace common
} // namespace control
} // namespace vehicle

#endif
