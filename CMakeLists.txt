# Gatekeeper robot client: the wire protocol, InferenceClient and PlaybackClient.
# Build it alone, or add it to another CMake project with FetchContent.
cmake_minimum_required(VERSION 3.24)
project(GatekeeperClient VERSION 0.1.0 LANGUAGES CXX)
include(GNUInstallDirs)
if(PROJECT_IS_TOP_LEVEL)
  include(CTest)
endif()
include(cmake/Options.cmake)
include(cmake/Dependencies.cmake)
include(cmake/BuildIdentity.cmake)
# Read the identity again when the source changes. Otherwise a client edited after
# configuring would be installed as clean.
file(GLOB_RECURSE client_sources CONFIGURE_DEPENDS include/*.h src/*.h src/*.cpp)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${client_sources})

# The installed headers without a library, for code that uses only a header such
# as host_clock.h and must not link the protocol.
add_library(gatekeeper_client_headers INTERFACE)
target_compile_features(gatekeeper_client_headers INTERFACE cxx_std_20)
target_include_directories(gatekeeper_client_headers INTERFACE
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

add_library(gatekeeper_robot_protocol
  src/robot_protocol/values.cpp
  src/robot_protocol/actions.cpp
  src/robot_protocol/client_messages.cpp
  src/robot_protocol/installation_ack.cpp
  src/robot_protocol/codec/codec.cpp
  src/robot_protocol/codec/messagepack.cpp
  src/robot_protocol/codec/schema.cpp
  src/robot_protocol/codec_values.cpp)
gatekeeper_client_target(gatekeeper_robot_protocol)
target_include_directories(gatekeeper_robot_protocol SYSTEM PRIVATE "${msgpack_cxx_SOURCE_DIR}/include")
target_compile_definitions(gatekeeper_robot_protocol PRIVATE MSGPACK_NO_BOOST)

# The model payload encoding. The clients use it privately; the Gatekeeper server
# links it directly, so its headers are installed too.
add_library(gatekeeper_openpi_payload
  src/openpi_payload/openpi.cpp
  src/openpi_payload/model_payload.cpp)
gatekeeper_client_target(gatekeeper_openpi_payload)
target_link_libraries(gatekeeper_openpi_payload PUBLIC gatekeeper_robot_protocol)
target_include_directories(gatekeeper_openpi_payload SYSTEM PRIVATE "${msgpack_cxx_SOURCE_DIR}/include")
target_compile_definitions(gatekeeper_openpi_payload PRIVATE MSGPACK_NO_BOOST)

add_library(gatekeeper_robot_client
  src/robot_client/playback.cpp
  src/robot_client/playback_actions.cpp
  src/robot_client/prepared_observation.cpp
  src/robot_client/client_support.cpp
  src/robot_client/client_core.cpp
  src/robot_client/inference_client.cpp
  src/robot_client/playback_client.cpp
  src/robot_client/client_transport.cpp)
gatekeeper_client_target(gatekeeper_robot_client)
target_link_libraries(gatekeeper_robot_client PUBLIC gatekeeper_robot_protocol Threads::Threads
  PRIVATE gatekeeper_openpi_payload)
target_include_directories(gatekeeper_robot_client SYSTEM PRIVATE "${boost_headers_SOURCE_DIR}")

foreach(component robot_protocol openpi_payload robot_client)
  target_include_directories(gatekeeper_${component} PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
endforeach()
add_library(Gatekeeper::robot_protocol ALIAS gatekeeper_robot_protocol)
add_library(Gatekeeper::robot_client ALIAS gatekeeper_robot_client)
add_library(Gatekeeper::openpi_payload ALIAS gatekeeper_openpi_payload)
add_library(Gatekeeper::client_headers ALIAS gatekeeper_client_headers)

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
include(cmake/Install.cmake)
