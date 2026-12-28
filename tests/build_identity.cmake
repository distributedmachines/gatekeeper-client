# The client package must name its commit, and admit uncommitted changes, including ones
# made after the build tree was configured.
# Git hooks export these. The commands below must not reach the caller's repository.
foreach(name GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE GIT_COMMON_DIR GIT_OBJECT_DIRECTORY)
  unset(ENV{${name}})
endforeach()
file(REMOVE_RECURSE "${WORK_ROOT}")
set(PROJECT_SOURCE_DIR "${WORK_ROOT}/client")
file(WRITE "${PROJECT_SOURCE_DIR}/CMakeLists.txt" "# client entry point\n")
function(expect name sha dirty)
  include("${CLIENT_ROOT}/cmake/BuildIdentity.cmake")
  if(NOT GATEKEEPER_CLIENT_SOURCE_SHA STREQUAL sha OR NOT GATEKEEPER_CLIENT_SOURCE_DIRTY STREQUAL dirty)
    message(FATAL_ERROR "${name}: got ${GATEKEEPER_CLIENT_SOURCE_SHA}, dirty ${GATEKEEPER_CLIENT_SOURCE_DIRTY}; expected ${sha}, dirty ${dirty}")
  endif()
endfunction()
# The build tree can be inside a checkout that doesn't track this copy.
expect(archive unversioned true)
find_package(Git QUIET)
if(NOT Git_FOUND)
  message(STATUS "Git not found: skipped the checkout cases")
  return()
endif()
foreach(arguments "init;--quiet" "add;."
    "-c;user.name=test;-c;user.email=test@example.invalid;-c;commit.gpgsign=false;commit;--quiet;--no-verify;-m;test")
  execute_process(COMMAND "${GIT_EXECUTABLE}" -c core.hooksPath=/dev/null ${arguments}
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}" COMMAND_ERROR_IS_FATAL ANY)
endforeach()
execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
  OUTPUT_VARIABLE commit OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
expect(clean "${commit}" false)
file(APPEND "${PROJECT_SOURCE_DIR}/CMakeLists.txt" "# edited\n")
expect(edited "${commit}" true)
