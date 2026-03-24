# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_lerobot_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED lerobot_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(lerobot_FOUND FALSE)
  elseif(NOT lerobot_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(lerobot_FOUND FALSE)
  endif()
  return()
endif()
set(_lerobot_CONFIG_INCLUDED TRUE)

# output package information
if(NOT lerobot_FIND_QUIETLY)
  message(STATUS "Found lerobot: 0.0.0 (${lerobot_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'lerobot' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${lerobot_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(lerobot_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${lerobot_DIR}/${_extra}")
endforeach()
