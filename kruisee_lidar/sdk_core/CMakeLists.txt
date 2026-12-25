cmake_minimum_required(VERSION 3.5)

project(sdk_core)

# Set the build type.  Options are:
#  Debug          : w/ debug symbols, w/o optimization
#  Release        : w/o debug symbols, w/ optimization
#  RelWithDebInfo : w/ debug symbols, w/ optimization
#  MinSizeRel     : w/o debug symbols, w/ optimization, stripped binaries

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

include_directories(${PROJECT_SOURCE_DIR}/include)

set(sdk_core_sources
    # common sources
    ${PROJECT_SOURCE_DIR}/common/configurator.cc
    ${PROJECT_SOURCE_DIR}/common/loader.cc
    ${PROJECT_SOURCE_DIR}/common/scripts.cc

    # dirvers sources
    ${PROJECT_SOURCE_DIR}/drivers/ethernet_win.cc
    ${PROJECT_SOURCE_DIR}/drivers/uart_win.cc

    ${PROJECT_SOURCE_DIR}/drivers/ethernet_unix.cc
    ${PROJECT_SOURCE_DIR}/drivers/uart_unix.cc

    ${PROJECT_SOURCE_DIR}/drivers/protocol.cc
    ${PROJECT_SOURCE_DIR}/drivers/lidar.cc

    # filters sources
    ${PROJECT_SOURCE_DIR}/filters/outlierfilter.cc
    ${PROJECT_SOURCE_DIR}/filters/search.cc
    ${PROJECT_SOURCE_DIR}/filters/smoother.cc
    ${PROJECT_SOURCE_DIR}/filters/trailingfilter.cc

    ${PROJECT_SOURCE_DIR}/sdkcore.cc
)

# add third_party library
include_directories(${PROJECT_SOURCE_DIR}/third_party/lua/include)
set(lua_sources
    # CORE CODE
    ${PROJECT_SOURCE_DIR}/third_party/lua/lapi.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lcode.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lctype.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/ldebug.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/ldo.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/ldump.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lfunc.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lgc.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/llex.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lmem.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lobject.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lopcodes.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/loslib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lparser.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lstate.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lstring.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/ltable.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/ltm.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lundump.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lvm.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lzio.c

    # LIB CODE
    ${PROJECT_SOURCE_DIR}/third_party/lua/lauxlib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lbaselib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lcorolib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/ldblib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/liolib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lmathlib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/loadlib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lstrlib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/ltablib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/lutf8lib.c
    ${PROJECT_SOURCE_DIR}/third_party/lua/linit.c
)

# add flann sources
include_directories(${PROJECT_SOURCE_DIR}/third_party/flann/src/cpp)
set(flann_sources
    ${PROJECT_SOURCE_DIR}/third_party/flann/src/cpp/flann/flann_cpp.cpp
)

# add lz4 sources
include_directories(${PROJECT_SOURCE_DIR}/third_party/lz4/lib)
set(lz4_sources
    ${PROJECT_SOURCE_DIR}/third_party/lz4/lib/lz4.c
    ${PROJECT_SOURCE_DIR}/third_party/lz4/lib/lz4frame.c
    ${PROJECT_SOURCE_DIR}/third_party/lz4/lib/lz4hc.c
    ${PROJECT_SOURCE_DIR}/third_party/lz4/lib/xxhash.c
)

add_library(${PROJECT_NAME} SHARED
    ${sdk_core_sources}
    ${lua_sources}
    ${flann_sources}
    ${lz4_sources}
)

if(CMAKE_HOST_WIN32)
target_link_libraries(${PROJECT_NAME} wsock32)
endif()

# NOTE: 不要在这里调用 install()。
# 本目录是通过 add_subdirectory() 挂进 ament 包的普通 CMake 子项目，
# 子目录中的 install(TARGETS) 会被 ament 的 --symlink-install 重写为
# "延迟到 install 阶段执行"，并依赖
#   <build>/kruisee_lidar/sdk_core/ament_cmake_symlink_install_targets_0_.cmake
# 该文件在增量构建时极易缺失，导致 install 阶段报
#   "include could not find requested file ... ament_cmake_symlink_install_targets_0_.cmake"
# 所有安装规则统一放到顶层 kruisee_lidar/CMakeLists.txt 中。