# Python bindings for the robot client. pip runs this through pyproject.toml.
# It adds the C++ client from the folder above, which never refers back here, so
# building the C++ client needs no Python.
cmake_minimum_required(VERSION 3.24)
project(GatekeeperClientPython VERSION 0.1.0 LANGUAGES CXX)
find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module)
add_subdirectory(.. client)
include(FetchContent)
# The PyPI release, because GitHub's archive lacks the robin-map submodule.
FetchContent_Declare(nanobind
  URL https://files.pythonhosted.org/packages/c7/1f/e28fae715401e8f57400e72aeaff4fde12046d31828164f34f61f0816da8/nanobind-3.1.0.tar.gz
  URL_HASH SHA256=6661e3dc1434d78781ccf7913442d90361dab395c3424efadb63bbb6ddea7ea3
  DOWNLOAD_EXTRACT_TIMESTAMP FALSE)
FetchContent_MakeAvailable(nanobind)

nanobind_add_module(_native NB_STATIC NB_SUPPRESS_WARNINGS NOMINSIZE
  src/module.cpp src/values.cpp src/decoders.cpp src/clients.cpp)
target_compile_features(_native PRIVATE cxx_std_20)
target_compile_options(_native PRIVATE -Wall -Wextra -Wconversion -Werror)
target_link_libraries(_native PRIVATE Gatekeeper::robot_client)

nanobind_add_stub(_native_stub MODULE _native OUTPUT _native.pyi
  PYTHON_PATH $<TARGET_FILE_DIR:_native> DEPENDS _native)

install(TARGETS _native LIBRARY DESTINATION gatekeeper_client COMPONENT python)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/_native.pyi"
  DESTINATION gatekeeper_client COMPONENT python)
