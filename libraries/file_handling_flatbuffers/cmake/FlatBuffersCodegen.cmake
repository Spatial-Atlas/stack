include(CMakeParseArguments)

function(generate_flatbuffer_sources)
  set(options)
  set(oneValueArgs SCHEMA_DIR GENERATED_DIR TARGET_NAME OUT_GENERATED_DIR OUT_GENERATED_HEADERS)
  set(multiValueArgs SCHEMAS)
  cmake_parse_arguments(FBS "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})

  if(NOT FBS_SCHEMA_DIR)
    message(FATAL_ERROR "generate_flatbuffer_sources requires SCHEMA_DIR")
  endif()
  if(NOT FBS_GENERATED_DIR)
    message(FATAL_ERROR "generate_flatbuffer_sources requires GENERATED_DIR")
  endif()
  if(NOT FBS_SCHEMAS)
    message(FATAL_ERROR "generate_flatbuffer_sources requires SCHEMAS")
  endif()
  if(NOT FBS_TARGET_NAME)
    message(FATAL_ERROR "generate_flatbuffer_sources requires TARGET_NAME")
  endif()

  find_program(FLATC_EXECUTABLE NAMES flatc)
  if(NOT FLATC_EXECUTABLE)
    message(FATAL_ERROR "ERROR: flatc compiler was not found. Install the package flatbuffers-compiler.")
  endif()

  set(generated_headers)
  foreach(schema_file IN LISTS FBS_SCHEMAS)
    get_filename_component(schema_basename "${schema_file}" NAME_WE)
    list(APPEND generated_headers "${FBS_GENERATED_DIR}/${schema_basename}_generated.h")
  endforeach()

  add_custom_command(
    OUTPUT ${generated_headers}
    COMMAND ${CMAKE_COMMAND} -E make_directory "${FBS_GENERATED_DIR}"
    COMMAND ${FLATC_EXECUTABLE}
      --cpp
      -I "${FBS_SCHEMA_DIR}"
      -o "${FBS_GENERATED_DIR}"
      ${FBS_SCHEMAS}
    DEPENDS ${FBS_SCHEMAS}
    COMMENT "Generating FlatBuffers C++ headers"
    VERBATIM
  )

  add_custom_target(${FBS_TARGET_NAME} DEPENDS ${generated_headers})

  if(FBS_OUT_GENERATED_DIR)
    set(${FBS_OUT_GENERATED_DIR} "${FBS_GENERATED_DIR}" PARENT_SCOPE)
  endif()
  if(FBS_OUT_GENERATED_HEADERS)
    set(${FBS_OUT_GENERATED_HEADERS} "${generated_headers}" PARENT_SCOPE)
  endif()
endfunction()
