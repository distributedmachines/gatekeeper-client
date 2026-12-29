include(CMakePackageConfigHelpers)
foreach(component robot_client robot_protocol openpi_payload client_headers)
  set_target_properties(gatekeeper_${component} PROPERTIES EXPORT_NAME ${component})
endforeach()
install(TARGETS gatekeeper_robot_protocol gatekeeper_openpi_payload gatekeeper_robot_client
  gatekeeper_client_headers
  EXPORT GatekeeperClientTargets
  ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT gatekeeper-cpp-sdk)
install(DIRECTORY include/ DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}" COMPONENT gatekeeper-cpp-sdk)
configure_package_config_file(cmake/GatekeeperClientConfig.cmake.in
  "${PROJECT_BINARY_DIR}/GatekeeperClientConfig.cmake"
  INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/GatekeeperClient")
write_basic_package_version_file("${PROJECT_BINARY_DIR}/GatekeeperClientConfigVersion.cmake"
  VERSION "${PROJECT_VERSION}" COMPATIBILITY SameMajorVersion)
install(FILES LICENSE THIRD_PARTY_NOTICES.md docs/SDK.md
  DESTINATION "${CMAKE_INSTALL_DATADIR}/gatekeeper-client" COMPONENT gatekeeper-cpp-sdk)
install(DIRECTORY licenses
  DESTINATION "${CMAKE_INSTALL_DATADIR}/gatekeeper-client" COMPONENT gatekeeper-cpp-sdk)
install(EXPORT GatekeeperClientTargets NAMESPACE Gatekeeper::
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/GatekeeperClient" COMPONENT gatekeeper-cpp-sdk)
install(FILES "${PROJECT_BINARY_DIR}/GatekeeperClientConfig.cmake"
  "${PROJECT_BINARY_DIR}/GatekeeperClientConfigVersion.cmake"
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/GatekeeperClient" COMPONENT gatekeeper-cpp-sdk)
