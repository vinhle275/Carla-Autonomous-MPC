#ifndef PARA_ARA_COM_GEN_CPP_IMPL_TYPE_ROADCORRIDORSTATE_H
#define PARA_ARA_COM_GEN_CPP_IMPL_TYPE_ROADCORRIDORSTATE_H

#include <cstdint>
#include "para/serialization/base/structure.h"

struct RoadCorridorState
{
    double map_road_min{-0.45};
    double map_road_max{3.90};
    std::uint8_t map_is_yellow_solid{1};
    std::uint8_t is_junction{0};

    PARA_STRUCTURE(RoadCorridorState, map_road_min, map_road_max, map_is_yellow_solid, is_junction);
};

#endif
