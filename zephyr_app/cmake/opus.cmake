# Build libopus (fixed point, ARM inline-asm DSP) as a Zephyr library.
#
# The file lists are taken from the *_sources.mk files that ship with Opus, so
# moving OPUS_DIR to a newer checkout picks up added/removed files by itself.

function(opus_mk_sources mk_file var out)
  file(READ ${OPUS_DIR}/${mk_file} _mk)
  string(REPLACE "\\\n" " " _mk "${_mk}")
  if(NOT _mk MATCHES "(^|\n)${var} *= *([^\n]*)")
    message(FATAL_ERROR "${var} not found in ${OPUS_DIR}/${mk_file}")
  endif()
  set(_list "${CMAKE_MATCH_2}")
  separate_arguments(_list)
  list(TRANSFORM _list PREPEND ${OPUS_DIR}/)
  set(${out} ${_list} PARENT_SCOPE)
endfunction()

opus_mk_sources(celt_sources.mk CELT_SOURCES       OPUS_CELT_SRCS)
opus_mk_sources(silk_sources.mk SILK_SOURCES       OPUS_SILK_SRCS)
opus_mk_sources(silk_sources.mk SILK_SOURCES_FIXED OPUS_SILK_FIXED_SRCS)
opus_mk_sources(opus_sources.mk OPUS_SOURCES       OPUS_API_SRCS)

zephyr_library_named(opus)
zephyr_library_sources(
  ${OPUS_CELT_SRCS}
  ${OPUS_SILK_SRCS}
  ${OPUS_SILK_FIXED_SRCS}
  ${OPUS_API_SRCS}
)
zephyr_library_include_directories(
  ${OPUS_DIR}/include
  ${OPUS_DIR}
  ${OPUS_DIR}/celt
  ${OPUS_DIR}/celt/arm
  ${OPUS_DIR}/silk
  ${OPUS_DIR}/silk/fixed
  ${OPUS_DIR}/silk/arm
  ${OPUS_DIR}/src
)
# Same configuration as the legacy Opus_Lib.cmake:
#   FIXED_POINT            integer DSP maths
#   OPUS_ARM_INLINE_*      ARMv4 / ARMv5E / ARMv6-media inline assembly (all in Thumb-2)
#   DISABLE_FLOAT_API      no float entry points, no float analysis (analysis.c/mlp.c)
#   VAR_ARRAYS             scratch buffers on the caller's stack -> large thread stacks
zephyr_library_compile_definitions(
  OPUS_BUILD
  HAVE_LRINTF
  HAVE_LRINT
  VAR_ARRAYS
  FIXED_POINT=1
  OPUS_ARM_INLINE_ASM
  OPUS_ARM_INLINE_EDSP
  OPUS_ARM_INLINE_MEDIA
  DISABLE_FLOAT_API
)
# Upstream code, built with Zephyr's warning set: silence what it trips over.
zephyr_library_compile_options(
  -Wno-maybe-uninitialized
  -Wno-unused-parameter
  -Wno-double-promotion
  -Wno-stringop-overflow
)
if(CONFIG_APP_OPUS_SPEED_OPTIMIZATIONS)
  zephyr_library_compile_options(-O2)
endif()
