set(MPC_UPSTREAM_DIR ${CMAKE_SOURCE_DIR}/mpc_upstream)

add_library(av_osqp_static STATIC
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/algebra_libs.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/auxil.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/csc_math.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/csc_utils.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/error.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/kkt.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/matrix.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/osqp_api.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/qdldl.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/qdldl_interface.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/scaling.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/util.c
    ${MPC_UPSTREAM_DIR}/third_party/osqp/src/vector.c
)
target_include_directories(av_osqp_static
    PUBLIC  ${MPC_UPSTREAM_DIR}/third_party/osqp/inc/public
    PRIVATE ${MPC_UPSTREAM_DIR}/third_party/osqp/inc/private
)

add_library(av_common INTERFACE)
target_include_directories(av_common INTERFACE ${MPC_UPSTREAM_DIR}/libs)

add_library(av_safety_guard STATIC
    ${MPC_UPSTREAM_DIR}/libs/safety_guard/collision_danger_zone.cpp
    ${MPC_UPSTREAM_DIR}/libs/safety_guard/emergency_safety_manager.cpp
)
target_compile_features(av_safety_guard PUBLIC cxx_std_20)
target_link_libraries(av_safety_guard PUBLIC av_common)

add_library(av_perception_core STATIC
    ${MPC_UPSTREAM_DIR}/libs/perception_core/road_corridor.cpp
    ${MPC_UPSTREAM_DIR}/libs/perception_core/obstacle_detector.cpp
    ${MPC_UPSTREAM_DIR}/libs/perception_core/yellow_line_detector.cpp
)
target_compile_features(av_perception_core PUBLIC cxx_std_20)
target_link_libraries(av_perception_core PUBLIC av_common)

add_library(av_mpc_core STATIC
    ${MPC_UPSTREAM_DIR}/libs/mpc_core/linearized_mpc_controller.cpp
)
target_compile_features(av_mpc_core PUBLIC cxx_std_20)
target_link_libraries(av_mpc_core PUBLIC av_common av_osqp_static av_perception_core)

add_executable(${PARA_APP_NAME})

Para_Target(${PARA_APP_NAME}
            PARA_GEN_DIR ${PARA_APP_GEN_DIR}
            PARA_LIBS_PRIVATE core exec log com
            OUTPUT_NAME ${PARA_APP_EXECUTABLE}
)

target_compile_features(${PARA_APP_NAME} PRIVATE cxx_std_20)

target_include_directories(${PARA_APP_NAME}
                           PRIVATE
                           ${PARA_APP_GEN_DIR}/include)

target_sources(${PARA_APP_NAME}
               PRIVATE
               vehicle/motion/vehiclestateserviceinterface_common.cpp
               vehicle/control/vehiclecontrolserviceinterface_common.cpp
               perception/perceptionserviceinterface_common.cpp
               mpccontrollerapptype_process/aa/port/rport_vehiclemotion.cpp
               mpccontrollerapptype_process/aa/port/rport_perception.cpp
               mpccontrollerapptype_process/aa/port/pport_vehiclecontrol.cpp
               mpccontrollerapptype_process/aa/mpccontrollerapptype.cpp
               mpc/stub_mpc_controller.cpp
               main.cpp
)

target_link_libraries(${PARA_APP_NAME}
                      PRIVATE
                      av_mpc_core
                      av_safety_guard
                      av_perception_core
                      av_common
)
