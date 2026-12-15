cmake_minimum_required(VERSION 3.22)
project(roboRacer LANGUAGES C CXX)

# Kohteet:
#   rr_controller     MPCC-säädin kirjastona (ei grafiikkaa, ei simulaattoria)
#   roboRacer         oma simulaatio + raylib-grafiikka (kaksi autoa)
#   mpc_benchmark     headless-ajo yhdellä autolla (check.sh)
#   model_consistency CarModel vs. acadosin MPC-malli (check.sh)
#   localization_check lidar-kartan säteenheitto vs. tarkka geometria (check.sh)
#   mapping_lap       kartoituskierros omassa simulaatiossa (check.sh)
#   slam_replay       SLAMin toisto lokista
#   rr_mpc_node       ROS 2 -solmu: estimaattori + säädin (vain jos ROS 2 on ladattu:
#                     source gazebo/ros_env.sh ennen cmakea)
#   rr_sim_sensors    ROS 2 -solmu: Gazebon anturit oikean auton muotoon
#   rr_localization   ROS 2 -solmu: lidar-paikannus (partikkelisuodin) -> /pose
#   rr_mapping        ROS 2 -solmu: kartoituskierros (GapFollower + SLAM)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Ydin (header-only s::core: dynamiikkamalli, integraattorit, linearisointi): ./core.
set(RR_CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/core)
add_subdirectory(${RR_CORE_DIR} ${CMAKE_BINARY_DIR}/s_core)
find_package(Threads REQUIRED)

# --- raylib ---
include(FetchContent)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
FetchContent_Declare(raylib GIT_REPOSITORY https://github.com/raysan5/raylib.git GIT_TAG 5.5 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(raylib)

# --- acados ---
# Järjestys: -DACADOS_DIR=..., ympäristömuuttuja ACADOS_SOURCE_DIR (acadosin oma käytäntö),
# ~/acados. acadosin on oltava käännetty (lib/libacados.so) ja acados_template asennettu
# Pythoniin RR_PYTHON.
set(_acados_default "$ENV{HOME}/acados")
if(DEFINED ENV{ACADOS_SOURCE_DIR})
  set(_acados_default "$ENV{ACADOS_SOURCE_DIR}")
endif()
set(ACADOS_DIR "${_acados_default}" CACHE PATH "acados (source dir with lib/ and include/)")
if(NOT EXISTS "${ACADOS_DIR}/lib")
  message(FATAL_ERROR "acados ei löydy: ${ACADOS_DIR}. Asenna acados (https://docs.acados.org) ja anna "
                      "-DACADOS_DIR=<polku> tai ympäristömuuttuja ACADOS_SOURCE_DIR.")
endif()
# Python, jossa acados_template, casadi, numpy, scipy: ./.venv, muuten python3.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.venv/bin/python")
  set(_python_default "${CMAKE_CURRENT_SOURCE_DIR}/.venv/bin/python")
else()
  find_program(_python_default python3 REQUIRED)
endif()
set(RR_PYTHON "${_python_default}" CACHE FILEPATH "Python with acados_template")

# Koodingenerointi konfiguroinnissa, build-hakemistoon (rata valitaan per build):
#  RR_TRACK (CSV, tracklib.py) -> generated/track_data.hpp  (C++: src/track.hpp)
#                              -> acados/c_generated_code    (solver; rata leivotaan siihen)
#  constants.py -> generated/shared_constants.hpp  (yhteiset vakiot, ks. model_consistency)
# Uudelleengenerointi, jos radan tai jonkin näistä skripteistä sisältö muuttuu (tiiviste
# tallennetaan leimaan). Toinen rata: cmake -B build_hairpin -DRR_TRACK=$PWD/tracks/hairpin.csv
set(RR_TRACK "${CMAKE_CURRENT_SOURCE_DIR}/tracks/random22.csv" CACHE FILEPATH "Rata (CSV, ks. tracklib.py)")
set(TRACK_LIB ${CMAKE_CURRENT_SOURCE_DIR}/tracklib.py)
set(CONSTANTS ${CMAKE_CURRENT_SOURCE_DIR}/constants.py)
set(OCP_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/src/robot/controller/acados.py)
set(TRACK_GEN_DIR ${CMAKE_BINARY_DIR}/generated)
set(ACADOS_GEN_ROOT ${CMAKE_BINARY_DIR}/acados)
set(GEN_DIR ${ACADOS_GEN_ROOT}/c_generated_code)
set(GEN_STAMP ${ACADOS_GEN_ROOT}/.generated)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${RR_TRACK} ${TRACK_LIB} ${CONSTANTS} ${OCP_SCRIPT})

file(SHA1 ${RR_TRACK} H_TRACK)
file(SHA1 ${TRACK_LIB} H_LIB)
file(SHA1 ${CONSTANTS} H_CONST)
file(SHA1 ${OCP_SCRIPT} H_OCP)
set(GEN_KEY "${RR_TRACK} ${H_TRACK} ${H_LIB} ${H_CONST} ${H_OCP}")
set(OLD_KEY "")
if(EXISTS ${GEN_STAMP})
  file(READ ${GEN_STAMP} OLD_KEY)
endif()
# run.sh / make_world.py lukevat tästä, mikä rata tähän buildiin on leivottu.
file(WRITE ${CMAKE_BINARY_DIR}/track_path.txt "${RR_TRACK}\n")

if(NOT OLD_KEY STREQUAL GEN_KEY)
  message(STATUS "Generoidaan rata ja acados-solver: ${RR_TRACK}")
  file(MAKE_DIRECTORY ${TRACK_GEN_DIR} ${ACADOS_GEN_ROOT})
  execute_process(COMMAND ${RR_PYTHON} ${TRACK_LIB} ${RR_TRACK} --export-header ${TRACK_GEN_DIR}/track_data.hpp
                  RESULT_VARIABLE R)
  if(NOT R EQUAL 0)
    message(FATAL_ERROR "tracklib.py: rata ei kelpaa (${RR_TRACK})")
  endif()
  execute_process(COMMAND ${RR_PYTHON} ${CONSTANTS} --export-header ${TRACK_GEN_DIR}/shared_constants.hpp
                  RESULT_VARIABLE R)
  if(NOT R EQUAL 0)
    message(FATAL_ERROR "constants.py: headerin vienti epäonnistui")
  endif()
  file(REMOVE_RECURSE ${GEN_DIR})
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env ACADOS_SOURCE_DIR=${ACADOS_DIR}
            LD_LIBRARY_PATH=${ACADOS_DIR}/lib RR_TRACK=${RR_TRACK} ${RR_PYTHON} ${OCP_SCRIPT}
    WORKING_DIRECTORY ${ACADOS_GEN_ROOT}
    RESULT_VARIABLE R OUTPUT_QUIET)
  if(NOT R EQUAL 0)
    message(FATAL_ERROR "acados-generointi epäonnistui (${R})")
  endif()
  file(WRITE ${GEN_STAMP} "${GEN_KEY}")
endif()
file(GLOB GEN_SOURCES ${GEN_DIR}/acados_solver_*.c ${GEN_DIR}/*_model/*.c
     ${GEN_DIR}/*_cost/*.c ${GEN_DIR}/*_constraints/*.c)

add_library(acados_gen STATIC ${GEN_SOURCES})
target_include_directories(acados_gen PUBLIC
  ${GEN_DIR} ${ACADOS_GEN_ROOT} ${TRACK_GEN_DIR} ${ACADOS_DIR}/include ${ACADOS_DIR}/include/acados
  ${ACADOS_DIR}/include/blasfeo/include ${ACADOS_DIR}/include/hpipm/include)
target_link_libraries(acados_gen PUBLIC
  ${ACADOS_DIR}/lib/libacados.so ${ACADOS_DIR}/lib/libhpipm.so
  ${ACADOS_DIR}/lib/libblasfeo.so ${ACADOS_DIR}/lib/libqpOASES_e.so m)
set_target_properties(acados_gen PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- säädin kirjastona ---
add_library(rr_controller STATIC src/robot/controller/controller.cpp)
target_include_directories(rr_controller PUBLIC src)
target_link_libraries(rr_controller PUBLIC s::core acados_gen)
target_compile_options(rr_controller PRIVATE -Wall -Wextra)

# --- oma simulaatio ---
add_executable(roboRacer main.cpp src/simulation/sim.cpp src/simulation/simThread.cpp src/graphics/graphics.cpp)
target_link_libraries(roboRacer PRIVATE rr_controller raylib Threads::Threads)

add_executable(mpc_benchmark tools/mpc_benchmark.cpp)
target_link_libraries(mpc_benchmark PRIVATE rr_controller)

add_executable(model_consistency tools/model_consistency.cpp)
target_link_libraries(model_consistency PRIVATE rr_controller)

add_executable(localization_check tools/localization_check.cpp)
target_link_libraries(localization_check PRIVATE rr_controller)

add_executable(mapping_lap tools/mapping_lap.cpp)
target_link_libraries(mapping_lap PRIVATE rr_controller)

add_executable(slam_replay tools/slam_replay.cpp)
target_link_libraries(slam_replay PRIVATE rr_controller)

set(RR_TARGETS roboRacer mpc_benchmark model_consistency localization_check mapping_lap slam_replay)
foreach(t ${RR_TARGETS})
  target_compile_options(${t} PRIVATE -Wall -Wextra)
endforeach()

# --- ROS 2 -solmu Gazeboa varten (valinnainen) ---
find_package(rclcpp QUIET)
if(rclcpp_FOUND)
  find_package(nav_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  set(ROS_LIBS rclcpp::rclcpp ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS})
  # rr_mpc_node: estimaattori + MPC (ajetaan myös oikeassa autossa)
  add_executable(rr_mpc_node gazebo/mpc_node.cpp)
  target_link_libraries(rr_mpc_node PRIVATE rr_controller ${ROS_LIBS})
  # rr_sim_sensors: Gazebon anturit oikean auton muotoon (vain simulaatiossa)
  add_executable(rr_sim_sensors gazebo/sim_sensors_node.cpp)
  target_link_libraries(rr_sim_sensors PRIVATE rr_controller ${ROS_LIBS})
  # rr_localization: lidar-paikannus (partikkelisuodin), julkaisee /pose
  add_executable(rr_localization gazebo/localization_node.cpp)
  target_link_libraries(rr_localization PRIVATE rr_controller ${ROS_LIBS})

  add_executable(rr_mapping gazebo/mapping_node.cpp)
  target_link_libraries(rr_mapping PRIVATE rr_controller ${ROS_LIBS})
  foreach(t rr_mpc_node rr_sim_sensors rr_localization rr_mapping)
    target_compile_options(${t} PRIVATE -Wall -Wextra)
  endforeach()
  list(APPEND RR_TARGETS rr_mpc_node rr_sim_sensors rr_localization rr_mapping)
  message(STATUS "ROS 2 löytyi: rakennetaan rr_mpc_node, rr_sim_sensors, rr_localization ja rr_mapping")
else()
  message(STATUS "ROS 2 ei ladattu: rr_mpc_node ohitetaan")
endif()

set_target_properties(${RR_TARGETS} PROPERTIES BUILD_RPATH "${ACADOS_DIR}/lib")
