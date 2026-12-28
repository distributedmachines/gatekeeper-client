FetchContent_MakeAvailable(Catch2)
# Catch string_view support must match the C++20 tests that link its archive.
target_compile_features(Catch2 PUBLIC cxx_std_20)
add_executable(gatekeeper_robot_client_tests playback.cpp codec.cpp helpers.cpp)
gatekeeper_client_target(gatekeeper_robot_client_tests)
target_link_libraries(gatekeeper_robot_client_tests PRIVATE
  gatekeeper_robot_client gatekeeper_openpi_payload Catch2::Catch2WithMain)
add_test(NAME gatekeeper_robot_client_tests COMMAND gatekeeper_robot_client_tests)
set_tests_properties(gatekeeper_robot_client_tests PROPERTIES TIMEOUT 120)
add_test(NAME client_build_identity COMMAND "${CMAKE_COMMAND}"
  "-DCLIENT_ROOT=${PROJECT_SOURCE_DIR}" "-DWORK_ROOT=${PROJECT_BINARY_DIR}/build-identity-test"
  -P "${CMAKE_CURRENT_SOURCE_DIR}/build_identity.cmake")

# Each public header compiles on its own, against only the client's targets.
file(GLOB_RECURSE client_headers RELATIVE "${PROJECT_SOURCE_DIR}/include"
  CONFIGURE_DEPENDS "${PROJECT_SOURCE_DIR}/include/gatekeeper/*.h")
set(header_sources)
foreach(header IN LISTS client_headers)
  string(MAKE_C_IDENTIFIER "${header}" name)
  set(source "${CMAKE_CURRENT_BINARY_DIR}/header_${name}.cpp")
  file(WRITE "${source}" "#include <${header}>\n")
  list(APPEND header_sources "${source}")
endforeach()
add_library(gatekeeper_client_public_headers OBJECT ${header_sources})
gatekeeper_client_target(gatekeeper_client_public_headers)
target_link_libraries(gatekeeper_client_public_headers PRIVATE gatekeeper_robot_client)
