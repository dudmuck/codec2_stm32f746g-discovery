# Codec2's speech modes and the 48 kHz sample-rate converters kept in
# src/codec2_resample.c. Section GC drops the disabled codec modes.
set(CODEC2_SRC ${REPO_ROOT}/codec2/src)
set(CODEC2_VERSION_MAJOR 2)
set(CODEC2_VERSION_MINOR 0)
set(CODEC2_VERSION_PATCH 0)
set(CODEC2_VERSION "${CODEC2_VERSION_MAJOR}.${CODEC2_VERSION_MINOR}.${CODEC2_VERSION_PATCH}")
# codec2.c reports the submodule commit, which Codec2's own build would provide.
execute_process(COMMAND git -C ${REPO_ROOT}/codec2 rev-parse --short HEAD
  OUTPUT_VARIABLE CODEC2_GIT_HASH OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT CODEC2_GIT_HASH)
  set(CODEC2_GIT_HASH unknown)
endif()
set(CODEC2_HEADERS ${CMAKE_CURRENT_BINARY_DIR}/codec2_headers)
configure_file(${REPO_ROOT}/codec2/cmake/version.h.in ${CODEC2_HEADERS}/codec2/version.h @ONLY)
zephyr_library_named(codec2_speech)
zephyr_library_sources(
  ${CMAKE_CURRENT_SOURCE_DIR}/src/codec2_alloc.c
  ${CODEC2_SRC}/codec2.c
  ${CODEC2_SRC}/codec2_fft.c
  ${CMAKE_CURRENT_SOURCE_DIR}/src/codec2_resample.c
  ${CODEC2_SRC}/interp.c
  ${CODEC2_SRC}/kiss_fft.c
  ${CODEC2_SRC}/kiss_fftr.c
  ${CODEC2_SRC}/lpc.c
  ${CODEC2_SRC}/lsp.c
  ${CODEC2_SRC}/nlp.c
  ${CODEC2_SRC}/pack.c
  ${CODEC2_SRC}/phase.c
  ${CODEC2_SRC}/postfilter.c
  ${CODEC2_SRC}/quantise.c
  ${CODEC2_SRC}/sine.c
  ${CMAKE_CURRENT_LIST_DIR}/codec2_codebooks/lsp.c
  ${CMAKE_CURRENT_LIST_DIR}/codec2_codebooks/dlsp.c
)
zephyr_library_include_directories(${CODEC2_SRC} ${CODEC2_HEADERS})
zephyr_library_compile_definitions(
  __EMBEDDED__
  GIT_HASH="${CODEC2_GIT_HASH}"
  CODEC2_MODE_EN_DEFAULT=0
  CODEC2_MODE_1600_EN=1
  CODEC2_MODE_3200_EN=1
)
if(CONFIG_APP_ADR OR CONFIG_APP_CODEC2_700C_LOOPBACK)
  zephyr_library_sources(
    ${CODEC2_SRC}/mbest.c
    ${CODEC2_SRC}/newamp1.c
    ${CMAKE_CURRENT_LIST_DIR}/codec2_codebooks/newamp1.c
    ${CMAKE_CURRENT_LIST_DIR}/codec2_codebooks/newamp1_energy.c
  )
  zephyr_library_compile_definitions(CODEC2_MODE_700C_EN=1)
endif()
# Match the single-precision optimization used by Codec2's STM32 build.
zephyr_library_compile_options(-O3 -fsingle-precision-constant -Wno-double-promotion -Wno-unused-parameter)
target_include_directories(app PRIVATE ${CODEC2_SRC} ${CODEC2_HEADERS})
target_link_libraries(app PRIVATE codec2_speech)
