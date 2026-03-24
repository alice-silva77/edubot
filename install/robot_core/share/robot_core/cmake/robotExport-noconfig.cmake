#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "robot_core::robot" for configuration ""
set_property(TARGET robot_core::robot APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(robot_core::robot PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/librobot.so"
  IMPORTED_SONAME_NOCONFIG "librobot.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS robot_core::robot )
list(APPEND _IMPORT_CHECK_FILES_FOR_robot_core::robot "${_IMPORT_PREFIX}/lib/librobot.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
