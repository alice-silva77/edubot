#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "robot_sim::robot_sim" for configuration ""
set_property(TARGET robot_sim::robot_sim APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(robot_sim::robot_sim PROPERTIES
  IMPORTED_LINK_INTERFACE_LANGUAGES_NOCONFIG "CXX"
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/librobot_sim.a"
  )

list(APPEND _IMPORT_CHECK_TARGETS robot_sim::robot_sim )
list(APPEND _IMPORT_CHECK_FILES_FOR_robot_sim::robot_sim "${_IMPORT_PREFIX}/lib/librobot_sim.a" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
