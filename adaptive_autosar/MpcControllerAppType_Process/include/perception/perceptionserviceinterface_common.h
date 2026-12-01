#ifndef PARA_COM_GEN_PERCEPTION_PERCEPTIONSERVICEINTERFACE_COMMON_H
#define PARA_COM_GEN_PERCEPTION_PERCEPTIONSERVICEINTERFACE_COMMON_H

#include "ara/com/com_fwd.h"
#include "impl_type_obstacleactor.h"
#include "impl_type_obstacleactorlist.h"
#include "impl_type_roadcorridorstate.h"
#include <cstdint>

namespace perception {
namespace common {

class PerceptionServiceInterface
{
public:
    std::uint32_t serviceContractVersionMajor = 1;
    std::uint32_t serviceContractVersionMinor = 0;
    static const ara::com::ServiceIdentifierType serviceIdentifier;
    static const ara::com::ServiceVersionType serviceVersion;
};

} // namespace common
} // namespace perception

#endif
