# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

option(LVGL_APPLY_PATCHES "Import the downstream LVGL patch series as commits during configuration" ON)

function(lvgl_apply_patches module_dir)
  if(NOT LVGL_APPLY_PATCHES)
    message(STATUS "LVGL: automatic patch application disabled")
    return()
  endif()

  find_package(Git REQUIRED)
  set(patch_dir "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/patches")
  set(helper "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/apply_patches.py")
  file(GLOB patches CONFIGURE_DEPENDS "${patch_dir}/*.patch")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${patch_dir}/base-revision"
    "${helper}"
    ${patches}
  )

  execute_process(
    COMMAND "${GIT_EXECUTABLE}" -C "${module_dir}" rev-parse --git-common-dir
    RESULT_VARIABLE git_result
    OUTPUT_VARIABLE git_dir
    ERROR_VARIABLE git_error
    OUTPUT_STRIP_TRAILING_WHITESPACE
  )
  if(NOT git_result EQUAL 0)
    message(FATAL_ERROR "Cannot find LVGL repository: ${git_error}")
  endif()
  cmake_path(ABSOLUTE_PATH git_dir BASE_DIRECTORY "${module_dir}" NORMALIZE)
  file(LOCK "${git_dir}/zephyr-lvgl-patches.lock" GUARD FUNCTION
    TIMEOUT 60 RESULT_VARIABLE lock_result
  )
  if(NOT lock_result STREQUAL "0")
    message(FATAL_ERROR "Cannot lock LVGL patch application: ${lock_result}")
  endif()
  execute_process(
    COMMAND "${PYTHON_EXECUTABLE}" "${helper}"
      --module "${module_dir}"
      --patch-dir "${patch_dir}"
      --work-dir "${CMAKE_BINARY_DIR}/lvgl-patches"
    RESULT_VARIABLE patch_result
    OUTPUT_VARIABLE patch_output
    ERROR_VARIABLE patch_error
    OUTPUT_STRIP_TRAILING_WHITESPACE
  )
  if(NOT patch_result EQUAL 0)
    message(FATAL_ERROR "${patch_error}")
  endif()
  message(STATUS "${patch_output}")
endfunction()
