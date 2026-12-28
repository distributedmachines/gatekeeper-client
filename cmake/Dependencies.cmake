# The pinned third-party sources. The Gatekeeper server pins the same MessagePack,
# Boost and Catch2, because both end up in one program. When another project adds this
# one with FetchContent, that project's earlier declarations win.
include(FetchContent)
find_package(Threads REQUIRED)
set(FETCHCONTENT_UPDATES_DISCONNECTED ON)
# The robot wire codec uses header-only MessagePack C++. The WebSocket transport
# uses Boost.Beast privately. Its release archive has flattened headers.
FetchContent_Declare(msgpack_cxx
  SOURCE_SUBDIR gatekeeper-headers-only
  URL https://codeload.github.com/msgpack/msgpack-c/tar.gz/refs/tags/cpp-7.0.0
  URL_HASH SHA256=070881ebea9208cf7e731fd5a46a11404025b2f260ab9527e32dfcb7c689fbfc
  DOWNLOAD_EXTRACT_TIMESTAMP FALSE)
set(MSGPACK_USE_BOOST OFF CACHE BOOL "" FORCE)
set(MSGPACK_CXX20 ON CACHE BOOL "" FORCE)
set(MSGPACK_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MSGPACK_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(MSGPACK_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(msgpack_cxx)
FetchContent_Declare(boost_headers
  URL https://archives.boost.io/release/1.90.0/source/boost_1_90_0.tar.bz2
  URL_HASH SHA256=49551aff3b22cbc5c5a9ed3dbc92f0e23ea50a0f7325b0d198b705e8ee3fc305
  DOWNLOAD_EXTRACT_TIMESTAMP FALSE)
FetchContent_MakeAvailable(boost_headers)
# The package reports the versions it was built with, so that a server can refuse to
# mix them. Read the headers: FETCHCONTENT_SOURCE_DIR_* can replace the pinned source.
file(STRINGS "${boost_headers_SOURCE_DIR}/boost/version.hpp" GATEKEEPER_CLIENT_BOOST_VERSION
  REGEX "^#define BOOST_VERSION +[0-9]+")
string(REGEX REPLACE "[^0-9]" "" GATEKEEPER_CLIENT_BOOST_VERSION "${GATEKEEPER_CLIENT_BOOST_VERSION}")
file(STRINGS "${msgpack_cxx_SOURCE_DIR}/include/msgpack/version_master.hpp" GATEKEEPER_CLIENT_MSGPACK_VERSION
  REGEX "^#define MSGPACK_VERSION_(MAJOR|MINOR|REVISION) +[0-9]+")
string(REGEX REPLACE "[^0-9;]" "" GATEKEEPER_CLIENT_MSGPACK_VERSION "${GATEKEEPER_CLIENT_MSGPACK_VERSION}")
string(REPLACE ";" "." GATEKEEPER_CLIENT_MSGPACK_VERSION "${GATEKEEPER_CLIENT_MSGPACK_VERSION}")
# Declared here, fetched only by test directories that call MakeAvailable.
FetchContent_Declare(Catch2
  URL https://codeload.github.com/catchorg/Catch2/tar.gz/refs/tags/v3.8.1
  URL_HASH SHA256=18b3f70ac80fccc340d8c6ff0f339b2ae64944782f8d2fca2bd705cf47cadb79
  DOWNLOAD_EXTRACT_TIMESTAMP FALSE)
