# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_qyh_canfd_device_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED qyh_canfd_device_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(qyh_canfd_device_FOUND FALSE)
  elseif(NOT qyh_canfd_device_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(qyh_canfd_device_FOUND FALSE)
  endif()
  return()
endif()
set(_qyh_canfd_device_CONFIG_INCLUDED TRUE)

# output package information
if(NOT qyh_canfd_device_FIND_QUIETLY)
  message(STATUS "Found qyh_canfd_device: 0.0.1 (${qyh_canfd_device_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'qyh_canfd_device' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${qyh_canfd_device_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(qyh_canfd_device_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "ament_cmake_export_include_directories-extras.cmake;ament_cmake_export_libraries-extras.cmake;ament_cmake_export_dependencies-extras.cmake")
foreach(_extra ${_extras})
  include("${qyh_canfd_device_DIR}/${_extra}")
endforeach()
