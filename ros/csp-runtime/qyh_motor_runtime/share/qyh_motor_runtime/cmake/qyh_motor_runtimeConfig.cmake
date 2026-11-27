# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_qyh_motor_runtime_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED qyh_motor_runtime_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(qyh_motor_runtime_FOUND FALSE)
  elseif(NOT qyh_motor_runtime_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(qyh_motor_runtime_FOUND FALSE)
  endif()
  return()
endif()
set(_qyh_motor_runtime_CONFIG_INCLUDED TRUE)

# output package information
if(NOT qyh_motor_runtime_FIND_QUIETLY)
  message(STATUS "Found qyh_motor_runtime: 0.1.0 (${qyh_motor_runtime_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'qyh_motor_runtime' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${qyh_motor_runtime_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(qyh_motor_runtime_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${qyh_motor_runtime_DIR}/${_extra}")
endforeach()
