cmake_minimum_required(VERSION 3.16)
project(orcp
        VERSION 0.1.0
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
)
add_library(orcp::orcp ALIAS orcp)

target_include_directories(orcp PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# No third-party dependencies, by design: the transport layer is POSIX termios
# and BSD sockets, so a consumer inherits nothing it did not ask for.
target_compile_options(orcp PRIVATE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion
)

if(ORCP_BUILD_TESTS)
    enable_testing()
    add_executable(test_parser tests/test_parser.cpp)
    target_link_libraries(test_parser PRIVATE orcp)
    target_include_directories(test_parser PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
    target_compile_options(test_parser PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME parser COMMAND test_parser)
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
