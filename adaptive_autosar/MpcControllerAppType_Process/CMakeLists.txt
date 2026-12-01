set(PARA_APP_NAME MpcControllerAppType_Process)
set(PARA_APP_EXECUTABLE MpcControllerAppType)
set(PARA_APP_VERSION 1.0.0)
set(PARA_APP_GEN_DIR ${CMAKE_CURRENT_SOURCE_DIR})

Para_App()

project(${PARA_APP_NAME}
        VERSION ${PARA_APP_VERSION}
        LANGUAGES C CXX)

add_subdirectory(src)
