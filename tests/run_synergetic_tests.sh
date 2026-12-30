#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p build/host_tests
L=Middlewares/Third_Party/LibXR
common_flags=(
  -std=c++20 -pthread -DLIBXR_DEFAULT_SCALAR=double -DLIBXR_LOG_LEVEL=0
  -DXR_LOG_MESSAGE_MAX_LEN=256 -DLIBXR_SYSTEM_linux=True
  -I$L/system/linux -I$L/lib/Eigen -I$L/src -I$L/src/{core,system,utils,structure,middleware,driver}
  -I$L/src/core/{assert,print,rw} -I$L/src/structure/queue
  -I$L/src/middleware/{database,logger,message,ramfs,terminal}
  -IModules/FHU-RoboMaster/Motor
)
g++ "${common_flags[@]}" -Wall -Wextra -Werror -IModules/QDU-Robomaster/CMD \
  Modules/FHU-RoboMaster/SynergeticGimbal/tests/control_test.cpp \
  -o build/host_tests/synergetic_control_test
build/host_tests/synergetic_control_test

# Drive one tick at a time with real CMD, Topic and Event dispatch.
g++ "${common_flags[@]}" -fno-access-control -IModules/QDU-Robomaster/CMD \
  Modules/FHU-RoboMaster/SynergeticGimbal/tests/output_test.cpp \
  "$L"/src/middleware/{event,message/topic,message/publish}.cpp \
  "$L"/src/{structure/lockfree_list,core/libxr_mem_o3,utils/crc_o3}.cpp \
  "$L"/system/linux/{mutex,semaphore}.cpp \
  -o build/host_tests/synergetic_output_test
build/host_tests/synergetic_output_test

g++ "${common_flags[@]}" -IModules/FHU-RoboMaster/RMMotor \
  -IModules/FHU-RoboMaster/RMMotorAncient -IModules/FHU-RoboMaster/VanguardDMMotor \
  SysID/tests/synergetic/synergetic_feedback_test.cpp $L/src/driver/can.cpp $L/system/linux/mutex.cpp \
  $L/src/core/libxr_mem_o3.cpp $L/src/structure/lockfree_list.cpp \
  -o build/host_tests/synergetic_feedback_test
build/host_tests/synergetic_feedback_test
