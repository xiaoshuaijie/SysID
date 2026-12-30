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
g++ -std=c++17 -Wall -Wextra -Werror -ISysID \
  SysID/tests/ident/ident_session.cpp -o build/host_tests/ident_session
build/host_tests/ident_session
g++ "${common_flags[@]}" -ISysID -IModules/FHU-RoboMaster/RMMotor \
  -IModules/FHU-RoboMaster/VanguardDMMotor SysID/tests/ident/ident_drivers.cpp \
  $L/src/driver/can.cpp $L/system/linux/mutex.cpp $L/src/core/libxr_mem_o3.cpp \
  $L/src/structure/lockfree_list.cpp -o build/host_tests/ident_drivers
build/host_tests/ident_drivers
python3 -B -m unittest discover -s SysID/tests/ident -v
