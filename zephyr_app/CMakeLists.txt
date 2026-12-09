# Zephyr port of the Opus-over-LoRa transceiver (STM32F746G-Discovery + LR2021).
#
#   west build -b stm32f746g_disco zephyr_app
#   west build -b stm32f746g_disco zephyr_app -- -DCONFIG_APP_MODEM_FSK=y
#   west build -b stm32f746g_disco zephyr_app -- -DOPUS_DIR=$HOME/src/opus

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(lora_opus_xcvr LANGUAGES C)

get_filename_component(REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/.. ABSOLUTE)

set(OPUS_DIR ${REPO_ROOT}/opus CACHE PATH "Opus source tree (the opus/ submodule by default)")
set(LR20XX_DRIVER_DIR ${REPO_ROOT}/lr20xx_driver)
set(CUBE_BSP_DIR ${REPO_ROOT}/STM32CubeF7/Drivers/BSP)

foreach(dir ${OPUS_DIR}/celt ${LR20XX_DRIVER_DIR}/src ${CUBE_BSP_DIR}/Components/wm8994)
  if(NOT EXISTS ${dir})
    message(FATAL_ERROR "${dir} not found: run `git submodule update --init` in ${REPO_ROOT}")
  endif()
endforeach()

include(cmake/opus.cmake)

# ---- Semtech LR20xx driver (unmodified, shared with the legacy build) --------
zephyr_library_named(lr20xx_driver)
zephyr_library_sources(
  ${LR20XX_DRIVER_DIR}/src/lr20xx_system.c
  ${LR20XX_DRIVER_DIR}/src/lr20xx_radio_common.c
  ${LR20XX_DRIVER_DIR}/src/lr20xx_radio_fifo.c
  ${LR20XX_DRIVER_DIR}/src/lr20xx_workarounds.c
  ${LR20XX_DRIVER_DIR}/src/lr20xx_regmem.c
)
zephyr_library_sources_ifdef(CONFIG_APP_MODEM_LORA ${LR20XX_DRIVER_DIR}/src/lr20xx_radio_lora.c)
if(CONFIG_APP_MODEM_FSK OR CONFIG_APP_CHANNEL_SCAN)
  zephyr_library_sources(${LR20XX_DRIVER_DIR}/src/lr20xx_radio_fsk.c)
endif()
zephyr_library_include_directories(${LR20XX_DRIVER_DIR}/inc)

# ---- WM8994 codec + SAI2 glue from the ST board support package --------------
# Zephyr has no WM8994 driver and its SAI driver cannot do the 4-slot TDM frame
# the on-board digital microphones need, so the audio path keeps ST's BSP code
# (compiled straight from the STM32CubeF7 submodule) on top of the STM32 HAL.
zephyr_library_named(bsp_audio)
zephyr_library_sources(
  ${CUBE_BSP_DIR}/STM32746G-Discovery/stm32746g_discovery_audio.c
  ${CUBE_BSP_DIR}/Components/wm8994/wm8994.c
)
zephyr_library_include_directories(${CUBE_BSP_DIR}/STM32746G-Discovery)
zephyr_library_compile_options(-Wno-unused-parameter -Wno-unused-variable)

# ---- Application -------------------------------------------------------------
target_sources(app PRIVATE
  src/main.c
  src/console.c
  src/stream.c
  src/audio.c
  src/audio_io.c
  src/sine_table.c
  src/ui.c
  src/radio/lr20xx_hal_zephyr.c
  src/radio/lr20xx.c
  src/radio/radio_lr20xx.c
  src/radio/radio.c
  ${REPO_ROOT}/opus_wrapper/opus_wrapper.c
)
# opus_wrapper.c calls printf() without including <stdio.h>
set_source_files_properties(${REPO_ROOT}/opus_wrapper/opus_wrapper.c
  PROPERTIES COMPILE_OPTIONS "-include;stdio.h")

target_include_directories(app PRIVATE
  src
  src/radio
  ${REPO_ROOT}/opus_wrapper
  ${OPUS_DIR}/include
  ${LR20XX_DRIVER_DIR}/inc
  ${CUBE_BSP_DIR}/STM32746G-Discovery
)

# Libraries created after find_package(Zephyr) are not picked up by the Zephyr
# link line on their own.
target_link_libraries(app PRIVATE opus lr20xx_driver bsp_audio)

if(CONFIG_APP_CODEC_LOOPBACK)
  target_sources(app PRIVATE src/loopback.c)
endif()
if(CONFIG_APP_CHANNEL_SCAN)
  target_sources(app PRIVATE src/channel_scan.c src/channel_scan_math.c)
endif()
if(CONFIG_APP_ADR)
  target_sources(app PRIVATE src/adr_stream.c src/adr_policy.c)
endif()
if(CONFIG_APP_FHSS_CAD_BENCH)
  target_sources(app PRIVATE src/fhss_cad_bench.c)
endif()
if(CONFIG_APP_CODEC_LOOPBACK OR CONFIG_APP_ADR)
  target_sources(app PRIVATE src/adr_format.c src/adr_codec.c)
  include(cmake/codec2.cmake)
endif()

target_compile_definitions(app PRIVATE ENABLE_LR20XX)
if(CONFIG_APP_MODEM_FSK)
  target_compile_definitions(app PRIVATE MODEM_FSK)
else()
  target_compile_definitions(app PRIVATE MODEM_LORA)
endif()
