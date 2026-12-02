# drivectl: portable C11 joint-drive control library. Built as a Zephyr library when included from a Zephyr
# app (ZEPHYR_BASE set), otherwise as a plain static + shared library for host SIL and ctypes tests.
cmake_minimum_required(VERSION 3.20)
set(DRIVECTL_SOURCES
  ${CMAKE_CURRENT_LIST_DIR}/src/foc.c
  ${CMAKE_CURRENT_LIST_DIR}/src/pi.c
  ${CMAKE_CURRENT_LIST_DIR}/src/encoder.c
  ${CMAKE_CURRENT_LIST_DIR}/src/traj.c
  ${CMAKE_CURRENT_LIST_DIR}/src/drive.c)
if(TARGET app)
  # Inside a Zephyr application: compile straight into the app target.
  target_sources(app PRIVATE ${DRIVECTL_SOURCES})
  target_include_directories(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
else()
  project(drivectl C)
  set(CMAKE_C_STANDARD 11)
  set(CMAKE_C_STANDARD_REQUIRED ON)
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Werror)
  add_library(drivectl STATIC ${DRIVECTL_SOURCES})
  target_include_directories(drivectl PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)
  target_link_libraries(drivectl PUBLIC m)
  set_target_properties(drivectl PROPERTIES POSITION_INDEPENDENT_CODE ON)
  add_library(drivectl_shared SHARED ${DRIVECTL_SOURCES} ${CMAKE_CURRENT_LIST_DIR}/sil/sil_api.c)
  target_include_directories(drivectl_shared PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)
  target_link_libraries(drivectl_shared PUBLIC m)
endif()
