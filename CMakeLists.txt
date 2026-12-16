cmake_minimum_required(VERSION 3.16)
project(orcp
        # 0.2.0: added wheel_async() and drain_async_replies(), which
        # orcp_ros2_control now requires. Additive, so semver says minor -- and
        # the version matters here because a consumer built against an older
        # install fails with "no member named 'wheel_async'" rather than
        # anything that names the real problem.
        VERSION 0.2.0
        DESCRIPTION "C++ client library for the Open Robot Control Protocol (ORCP)"
        LANGUAGES CXX)

# C++17, not something newer: ROS 2 Jazzy builds at 17, and orcp_ros2_control
# is the first consumer. Raising this later is easy; discovering at link time
# that the plugin cannot use the library is not.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ORCP_BUILD_TESTS "Build the orcp-cpp test suite" ON)

add_library(orcp
    src/parser.cpp
    src/transport.cpp
    src/client.cpp
)
add_library(orcp::orcp ALIAS orcp)

# ⚠️ PUBLIC, and required even though the library spawns no threads yet: on
# Linux std::this_thread and the client layer's reader thread need -pthread at
# link time, and a consumer linking orcp::orcp must inherit it. macOS needs
# nothing, which is exactly why omitting this builds fine here and fails in the
# ROS 2 image.
find_package(Threads REQUIRED)
target_link_libraries(orcp PUBLIC Threads::Threads)

target_include_directories(orcp PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# ⚠️ Position-independent code, although this is a STATIC library.
#
# The first consumer is a pluginlib plugin, and every pluginlib plugin is a
# shared object. Linking a non-PIC static archive into a shared library fails
# outright on aarch64 and x86-64 Linux — "relocation ... can not be used when
# making a shared object; recompile with -fPIC" — so without this the library
# cannot be used for the job it was written for.
#
# ⚠️ Nothing on macOS catches this: Mach-O builds everything position
# independent, so the omission is invisible until the ROS 2 image links it.
# Linking into an EXECUTABLE works either way, so a consumer test that builds
# a program rather than a shared library does not catch it either.
set_target_properties(orcp PROPERTIES POSITION_INDEPENDENT_CODE ON)

# No third-party dependencies, by design: the transport layer is POSIX termios
# and BSD sockets, so a consumer inherits nothing it did not ask for.
target_compile_options(orcp PRIVATE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion
)

if(ORCP_BUILD_TESTS)
    enable_testing()
    foreach(suite parser transport client)
        add_executable(test_${suite} tests/test_${suite}.cpp)
        target_link_libraries(test_${suite} PRIVATE orcp)
        target_include_directories(test_${suite} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
        target_compile_options(test_${suite} PRIVATE -Wall -Wextra -Wpedantic)
        add_test(NAME ${suite} COMMAND test_${suite})
    endforeach()

endif()

include(GNUInstallDirs)
install(TARGETS orcp EXPORT orcpTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT orcpTargets
        FILE orcpTargets.cmake
        NAMESPACE orcp::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/orcp)

# ⚠️ orcpTargets.cmake alone is NOT enough: find_package(orcp) looks for
# orcpConfig.cmake and fails without it, however complete the targets file is.
# Installing only the targets produced a package that installed cleanly and
# could not be consumed at all.
include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/orcpConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/orcpConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/orcp)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/orcpConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMinorVersion)
install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/orcpConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/orcpConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/orcp)
