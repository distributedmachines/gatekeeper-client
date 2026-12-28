# The revision this client is built from. The installed package exports it, and a server
# built against that package records it. Archives work without Git, but are never
# reported as clean.
set(GATEKEEPER_ARCHIVE_REVISION "unversioned" CACHE STRING "Declared archive source revision")
find_package(Git QUIET)
set(GATEKEEPER_CLIENT_SOURCE_SHA "${GATEKEEPER_ARCHIVE_REVISION}")
set(GATEKEEPER_CLIENT_SOURCE_DIRTY true)
if(Git_FOUND)
  # An archive may sit inside an unrelated Git checkout, where this file isn't tracked.
  execute_process(COMMAND "${GIT_EXECUTABLE}" ls-files --error-unmatch CMakeLists.txt
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}" RESULT_VARIABLE client_tracked
    OUTPUT_QUIET ERROR_QUIET)
  execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    RESULT_VARIABLE client_git_result OUTPUT_VARIABLE client_git_sha
    OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(client_git_result EQUAL 0 AND client_tracked EQUAL 0)
    set(GATEKEEPER_CLIENT_SOURCE_SHA "${client_git_sha}")
    execute_process(COMMAND "${GIT_EXECUTABLE}" status --porcelain -- . WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
      RESULT_VARIABLE client_status_result OUTPUT_VARIABLE client_status OUTPUT_STRIP_TRAILING_WHITESPACE)
    if(client_status_result EQUAL 0 AND client_status STREQUAL "")
      set(GATEKEEPER_CLIENT_SOURCE_DIRTY false)
    endif()
  endif()
endif()
