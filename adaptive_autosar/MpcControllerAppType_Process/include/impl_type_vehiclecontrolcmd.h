#ifndef PARA_ARA_COM_GEN_CPP_IMPL_TYPE_VEHICLECONTROLCMD_H
#define PARA_ARA_COM_GEN_CPP_IMPL_TYPE_VEHICLECONTROLCMD_H

#include "para/serialization/base/structure.h"

struct VehicleControlCmd
{
    float steering_angle{};
    float acceleration{};

    PARA_STRUCTURE(VehicleControlCmd, steering_angle, acceleration);
};

#endif // PARA_ARA_COM_GEN_CPP_IMPL_TYPE_VEHICLECONTROLCMD_H
