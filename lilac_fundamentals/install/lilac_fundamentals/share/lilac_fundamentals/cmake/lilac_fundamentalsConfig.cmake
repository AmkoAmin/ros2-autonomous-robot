# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_lilac_fundamentals_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED lilac_fundamentals_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(lilac_fundamentals_FOUND FALSE)
  elseif(NOT lilac_fundamentals_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(lilac_fundamentals_FOUND FALSE)
  endif()
  return()
endif()
set(_lilac_fundamentals_CONFIG_INCLUDED TRUE)

# output package information
if(NOT lilac_fundamentals_FIND_QUIETLY)
  message(STATUS "Found lilac_fundamentals: 1.0.0 (${lilac_fundamentals_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'lilac_fundamentals' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${lilac_fundamentals_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(lilac_fundamentals_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${lilac_fundamentals_DIR}/${_extra}")
endforeach()
