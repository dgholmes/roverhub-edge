# Builds against the SDK's bundled middleware WITHOUT installing it system-wide.
#
# The vendored low_level/cpp/CMakeLists.txt expects dds-middleware-with-thirdparty
# to have been dpkg -i'd into /usr/local. That needs root, and the Jetson's sudo
# wants a password no script here has a terminal to type into. The same .deb
# unpacks with `dpkg-deb -x` as an ordinary user into a prefix, which is what
# build.sh does -- so point DOBOT_MW_PREFIX at that prefix's
# dobot_algs/middleware directory and nothing needs installing at all.
cmake_minimum_required(VERSION 3.16)
project(roverhub_bms_reader LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT DEFINED DOBOT_MW_PREFIX)
    message(FATAL_ERROR
        "DOBOT_MW_PREFIX is not set. Pass the unpacked middleware prefix, e.g.\n"
        "  cmake -DDOBOT_MW_PREFIX=$HOME/.local/share/dobot-mw/dobot_algs/middleware ..\n"
        "or just run ./build.sh, which unpacks the .deb and sets this for you.")
endif()

find_library(DDS_MIDDLEWARE_LIB dds_middleware PATHS ${DOBOT_MW_PREFIX}/lib REQUIRED NO_DEFAULT_PATH)
find_library(DDSCXX_LIB         ddscxx         PATHS ${DOBOT_MW_PREFIX}/lib REQUIRED NO_DEFAULT_PATH)
find_library(DDSC_LIB           ddsc           PATHS ${DOBOT_MW_PREFIX}/lib REQUIRED NO_DEFAULT_PATH)

# Linking the bundled .so files directly rather than via find_package: the
# shipped CycloneDDS-CXX cmake config resolves its own iceoryx dependencies
# against absolute paths from the machine it was built on, which do not exist
# here. Every library we need sits in one directory, so a plain link is both
# simpler and less fragile.
set(MW_INCLUDES
    ${DOBOT_MW_PREFIX}/include
    ${DOBOT_MW_PREFIX}/include/ddscxx
    ${DOBOT_MW_PREFIX}/include/iceoryx/v2.0.0)

add_executable(bms_reader bms_reader.cc)
target_include_directories(bms_reader PRIVATE ${MW_INCLUDES})
target_link_libraries(bms_reader PRIVATE ${DDS_MIDDLEWARE_LIB} ${DDSCXX_LIB} ${DDSC_LIB} pthread)

add_executable(nav_probe nav_probe.cc)
target_include_directories(nav_probe PRIVATE ${MW_INCLUDES})
target_link_libraries(nav_probe PRIVATE ${DDS_MIDDLEWARE_LIB} ${DDSCXX_LIB} ${DDSC_LIB} pthread)

add_executable(dds_topic_scan dds_topic_scan.cc)
target_include_directories(dds_topic_scan PRIVATE ${MW_INCLUDES})
target_link_libraries(dds_topic_scan PRIVATE ${DDSC_LIB} pthread)

# Without this the binaries find no libddscxx at run time, because the prefix is
# not on the default loader path -- the whole point of not installing it.
set_target_properties(bms_reader nav_probe dds_topic_scan PROPERTIES
    BUILD_RPATH "${DOBOT_MW_PREFIX}/lib"
    INSTALL_RPATH "${DOBOT_MW_PREFIX}/lib")
