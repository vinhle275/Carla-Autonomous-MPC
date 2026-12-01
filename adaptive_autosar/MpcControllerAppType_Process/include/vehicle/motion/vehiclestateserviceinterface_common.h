#ifndef PARA_COM_GEN_VEHICLE_MOTION_VEHICLESTATESERVICEINTERFACE_COMMON_H
#define PARA_COM_GEN_VEHICLE_MOTION_VEHICLESTATESERVICEINTERFACE_COMMON_H

#include "ara/com/com_fwd.h"
#include "impl_type_trajectorypoint.h"
#include "impl_type_trajectorylist.h"
#include <cstdint>

namespace vehicle {
namespace motion {
namespace common {

class VehicleStateServiceInterface
{
public:
    std::uint32_t serviceContractVersionMajor = 1;
    std::uint32_t serviceContractVersionMinor = 0;
    static const ara::com::ServiceIdentifierType serviceIdentifier;
    static const ara::com::ServiceVersionType serviceVersion;
};

} // namespace common
} // namespace motion
} // namespace vehicle

#endif
