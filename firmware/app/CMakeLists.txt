# Helix Drive joint firmware (Zephyr). ADR 0002: targets mps2/an521/cpu0 (QEMU HIL), nucleo_g431rb (build,
# size, MCUboot image). The control law is the portable drivectl library.
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(helix_drive LANGUAGES C)

include(${CMAKE_CURRENT_SOURCE_DIR}/../lib/drivectl/CMakeLists.txt)

target_sources(app PRIVATE
  src/main.c
  src/frame.c
  src/hil_link.c
  src/ctrl_task.c
  src/comms_task.c
  src/supervisor.c
  src/breadcrumb.c
  src/pwm_hal.c)
target_sources_ifdef(CONFIG_SHELL app PRIVATE src/shell_cmds.c)
target_include_directories(app PRIVATE src)
