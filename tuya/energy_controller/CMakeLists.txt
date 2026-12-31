##
# @file CMakeLists.txt
# @brief TuyaOpen application: ESP32-S3 bare-metal energy controller
#
# scripts/setup_tuyaopen.ps1 copies this directory (together with the
# repository-root c_drivers/ folder) into:
#   third_party/TuyaOpen/apps/tuya_cloud/energy_controller/
#
# The app sources live in src/, the portable C drivers in c_drivers/.
##

# APP_PATH
set(APP_PATH ${CMAKE_CURRENT_LIST_DIR})

# APP_NAME
get_filename_component(APP_NAME ${APP_PATH} NAME)

# APP_SRCS
aux_source_directory(${APP_PATH}/src APP_SRCS)
aux_source_directory(${APP_PATH}/c_drivers/src APP_DRIVER_SRCS)
list(APPEND APP_SRCS ${APP_DRIVER_SRCS})

# APP_INC
set(APP_INC
    ${APP_PATH}/src
    ${APP_PATH}/c_drivers/include
)

########################################
# Target Configure
########################################
add_library(${EXAMPLE_LIB})

target_sources(${EXAMPLE_LIB}
    PRIVATE
        ${APP_SRCS}
    )

target_include_directories(${EXAMPLE_LIB}
    PRIVATE
        ${APP_INC}
    )
