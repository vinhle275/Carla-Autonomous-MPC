#ifndef PARA_ARA_COM_GEN_CPP_IMPL_TYPE_OBSTACLEACTOR_H
#define PARA_ARA_COM_GEN_CPP_IMPL_TYPE_OBSTACLEACTOR_H

#include <cstdint>
#include "para/serialization/base/structure.h"

struct ObstacleActor
{
    std::int32_t id{};
    double x{};
    double y{};
    double z{};
    double yaw_rad{};
    double extent_x{};
    double extent_y{};
    double vx{};
    double vy{};
    std::uint8_t is_vehicle{};

    PARA_STRUCTURE(ObstacleActor, id, x, y, z, yaw_rad, extent_x, extent_y, vx, vy, is_vehicle);
};

#endif
