# Builds against an installed GatekeeperClient package and nothing else: no
# server package, no source tree.
cmake_minimum_required(VERSION 3.24)
project(GatekeeperClientConsumer LANGUAGES CXX)
find_package(GatekeeperClient CONFIG REQUIRED)
if(TARGET Gatekeeper::records OR TARGET Gatekeeper::utils)
  message(FATAL_ERROR "The client package must not bring in server targets")
endif()
foreach(target Gatekeeper::robot_client Gatekeeper::robot_protocol Gatekeeper::openpi_payload)
  get_target_property(links ${target} INTERFACE_LINK_LIBRARIES)
  if(links MATCHES "OpenSSL|spdlog|msgpack|Gatekeeper::utils|Gatekeeper::records")
    message(FATAL_ERROR "${target} acquired a server dependency: ${links}")
  endif()
endforeach()
add_executable(client_consumer main.cpp)
target_compile_features(client_consumer PRIVATE cxx_std_20)
target_link_libraries(client_consumer PRIVATE Gatekeeper::robot_client)

# Robots link the payload library only as a private detail of the client.
get_target_property(robot_links Gatekeeper::robot_client INTERFACE_LINK_LIBRARIES)
list(REMOVE_ITEM robot_links "$<LINK_ONLY:Gatekeeper::openpi_payload>")
if(NOT robot_links STREQUAL "Gatekeeper::robot_protocol;Threads::Threads")
  message(FATAL_ERROR "Gatekeeper::robot_client acquired a link dependency: ${robot_links}")
endif()

# Each installed header gets its own translation unit, so no other header can
# supply an include it forgot.
get_target_property(include_root Gatekeeper::robot_client INTERFACE_INCLUDE_DIRECTORIES)
list(GET include_root 0 include_root)
file(GLOB_RECURSE headers RELATIVE "${include_root}" "${include_root}/gatekeeper/*.h")
if(NOT headers)
  message(FATAL_ERROR "No installed client headers under ${include_root}")
endif()
set(sources)
foreach(header IN LISTS headers)
  string(MAKE_C_IDENTIFIER "${header}" name)
  set(source "${CMAKE_CURRENT_BINARY_DIR}/header_${name}.cpp")
  file(WRITE "${source}" "#include <${header}>\n")
  list(APPEND sources "${source}")
endforeach()
add_library(client_public_headers OBJECT ${sources})
target_compile_features(client_public_headers PRIVATE cxx_std_20)
target_link_libraries(client_public_headers PRIVATE Gatekeeper::robot_client)

# The header-only target must bring its own C++20 requirement and no libraries, so
# this object sets no language level.
get_target_property(header_links Gatekeeper::client_headers INTERFACE_LINK_LIBRARIES)
if(header_links)
  message(FATAL_ERROR "Gatekeeper::client_headers acquired a link dependency: ${header_links}")
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/headers_only.cpp"
  "#include <gatekeeper/openpi_payload/model_payload.h>\n#include <gatekeeper/robot_protocol/ingress.h>\n")
add_library(client_headers_only OBJECT "${CMAKE_CURRENT_BINARY_DIR}/headers_only.cpp")
target_link_libraries(client_headers_only PRIVATE Gatekeeper::client_headers)

# This test consumer deliberately opts into matching an instrumented client.
# The installed package does not inject sanitizer settings into consumers.
if(GatekeeperClient_SANITIZERS)
  foreach(target client_consumer client_public_headers)
    target_compile_options(${target} PRIVATE "-fsanitize=${GatekeeperClient_SANITIZER_KIND}" -fno-omit-frame-pointer)
    target_link_options(${target} PRIVATE "-fsanitize=${GatekeeperClient_SANITIZER_KIND}")
  endforeach()
endif()
