#ifndef PARA_ARA_COM_GEN_CPP_IMPL_TYPE_TRAJECTORYPOINT_H
#define PARA_ARA_COM_GEN_CPP_IMPL_TYPE_TRAJECTORYPOINT_H

#include "para/serialization/base/structure.h"

struct TrajectoryPoint
{
    double x{};
    double y{};
    double yaw{};
    double v_ref{};

    PARA_STRUCTURE(TrajectoryPoint, x, y, yaw, v_ref);
};

#endif // PARA_ARA_COM_GEN_CPP_IMPL_TYPE_TRAJECTORYPOINT_H
