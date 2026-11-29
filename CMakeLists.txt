#
#    Simple Satellite Operations  CMakeLists.txt
#
#    Copyright (C) 2025  Johnathan K Burchill
#
#    This program is free software: you can redistribute it and/or modify
#    it under the terms of the GNU General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    This program is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU General Public License for more details.
#
#    You should have received a copy of the GNU General Public License
#    along with this program.  If not, see <https://www.gnu.org/licenses/>.
#

cmake_minimum_required(VERSION 3.10)
project(simple_sat_ops)

# Standard install layout (CMAKE_INSTALL_BINDIR = bin, _DATADIR = share, ...),
# all relative to CMAKE_INSTALL_PREFIX (defaults to /usr/local). Lets the
# install targets honour a custom prefix and DESTDIR staging instead of
# hardcoding /usr/local.
include(GNUInstallDirs)

# Emit compile_commands.json so clangd (LSP) gets exact per-file flags and
# include paths. Symlink it into the source root once: `ln -sf
# build/compile_commands.json compile_commands.json`. clangd prefers it over
# the hand-maintained compile_flags.txt fallback.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Optimization/debug flags come from CMAKE_BUILD_TYPE so a release build is
# possible (cmake -DCMAKE_BUILD_TYPE=Release). Only fall back to the historical
# unoptimized + debug default when the caller picked no build type and set no
# explicit -O, so existing `cmake ..` invocations keep building the same way.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_C_FLAGS MATCHES "-O")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O0 -g")
endif()
#set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O0 -g -fsanitize=address")

# Catch buffer-truncation bugs on the dev host so they don't slip to
# the RAO Linux build. These are GCC warnings; Apple clang doesn't implement
# them and just emits one "unknown warning option" note (the build still
# proceeds), so the real truncation check is scripts/lint_warnings.sh running
# gcc. Stay at level 1 (the plain flag): it flags only *definite* truncation.
# The =2 level adds worst-case warnings -- it assumes a double can print ~310
# chars and that any caller-provided buffer could be length 1 -- which are
# false positives on safe code (this fires even at -O0). lint_warnings.sh can
# run a one-off =2 sweep when auditing.
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wformat-truncation -Wformat-overflow")

# Sources live under src/<area>/. Every #include in the codebase is the
# bare form `#include "foo.h"`, so we register every area as an include
# directory once here and avoid editing thousands of include lines. New
# areas: add the path below and `git mv` files into it.
include_directories(
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/src/dsp
    ${CMAKE_SOURCE_DIR}/src/audio
    ${CMAKE_SOURCE_DIR}/src/proto
    ${CMAKE_SOURCE_DIR}/src/beacon
    ${CMAKE_SOURCE_DIR}/src/orbit
    ${CMAKE_SOURCE_DIR}/src/hw
    ${CMAKE_SOURCE_DIR}/src/pipeline
    ${CMAKE_SOURCE_DIR}/src/ipc
    ${CMAKE_SOURCE_DIR}/src/db
    ${CMAKE_SOURCE_DIR}/src/cli
    ${CMAKE_SOURCE_DIR}/src/ui
    ${CMAKE_SOURCE_DIR}/src/control
    ${CMAKE_SOURCE_DIR}/src/plan
    ${CMAKE_BINARY_DIR}/generated
    ${CMAKE_SOURCE_DIR}/sgp4sdp4
)

# Bake the git commit into sso_version.h so every tool's -V / --version
# can report which build it is (see cmake/sso_version.h.in). Captured at
# configure time; CMAKE_CONFIGURE_DEPENDS on the git refs below makes a
# commit retrigger configure, so a plain `make` after committing
# regenerates the header. configure_file only rewrites it when the
# contents actually change, so unchanged rebuilds don't recompile.
find_package(Git QUIET)
set(SSO_VERSION_COMMIT "unknown")
set(SSO_VERSION_DATE "")
set(SSO_VERSION_DIRTY "")
if (Git_FOUND)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_SOURCE_DIR} rev-parse --short=12 HEAD
        OUTPUT_VARIABLE _sso_commit OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET RESULT_VARIABLE _sso_rc)
    if (_sso_rc EQUAL 0 AND NOT _sso_commit STREQUAL "")
        set(SSO_VERSION_COMMIT "${_sso_commit}")
    endif()
    execute_process(
        COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_SOURCE_DIR} show -s --format=%cs HEAD
        OUTPUT_VARIABLE SSO_VERSION_DATE OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} -C ${CMAKE_SOURCE_DIR} status --porcelain
        OUTPUT_VARIABLE _sso_dirty OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if (NOT _sso_dirty STREQUAL "")
        set(SSO_VERSION_DIRTY "-dirty")
    endif()
    foreach (_gitfile logs/HEAD index)
        if (EXISTS ${CMAKE_SOURCE_DIR}/.git/${_gitfile})
            set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
                         ${CMAKE_SOURCE_DIR}/.git/${_gitfile})
        endif()
    endforeach()
endif()
configure_file(${CMAKE_SOURCE_DIR}/cmake/sso_version.h.in
               ${CMAKE_BINARY_DIR}/generated/sso_version.h @ONLY)

# SDR-only build. The CAT-radio dispatcher (radio.c + radio_*.c) and the
# ALSA-bound tools (tx_tone, tx_white_noise, tx_frame, rx_capture,
# rx_live) have been retired. Hardware control of the RF chain now goes
# through the B210 (libuhd) directly; operator coordination is in-band
# over the sso_ipc socket (see src/ipc/sso_*.c).
find_package(PkgConfig REQUIRED)
pkg_check_modules(NCURSES ncurses)
# The wide-character build, for mission_planner's box and block glyphs
pkg_check_modules(NCURSESW ncursesw)
pkg_check_modules(OPENSSL libcrypto)
pkg_check_modules(SQLITE3 sqlite3)
pkg_check_modules(RAYLIB raylib)
# libsndfile decodes SatNOGS .ogg (and .wav/.flac) straight to PCM in
# memory, so rx_replay can replay a SatNOGS audio recording. Optional:
# without it, rx_replay still handles .wav/.iq, and .ogg errors with a
# clear hint.
pkg_check_modules(SNDFILE sndfile)
# Build the vendored sgp4sdp4 as part of this project. The library target
# declares its source directory as a PUBLIC include path, so every target
# that links against it automatically gets <sgp4sdp4.h> on the include
# search path without any extra target_include_directories call here.
add_subdirectory(sgp4sdp4)
set(SGP4SDP4_LIB sgp4sdp4)
# pthread for the sso_audit writer thread + the rx_session worker.
# Used by target_link_sso_core() and the simple_sat_ops link line.
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

# packet_db is a shared dependency of every receiver: rx_decode,
# rx_replay, b210_rx_tx all tap emit_frame and write each decoded
# packet into a project-wide SQLite store.
if (NOT SQLITE3_FOUND)
    message(WARNING "sqlite3 not found via pkg-config; packet_db will "
                    "compile as a no-op stub. Install sqlite3 (`brew "
                    "install sqlite` on macOS) for full DB support.")
endif()
function(target_link_packet_db target)
    target_sources(${target} PRIVATE src/db/packet_db.c)
    if (SQLITE3_FOUND)
        target_compile_definitions(${target} PRIVATE WITH_SQLITE3)
        target_include_directories(${target} PRIVATE ${SQLITE3_INCLUDE_DIRS})
        target_link_directories(${target} PRIVATE ${SQLITE3_LIBRARY_DIRS})
        target_link_libraries(${target} PRIVATE ${SQLITE3_LIBRARIES})
    endif()
endfunction()

# UHD is required for the B210-side tools (b210_rx_capture, b210_rx_tx,
# tx_frame_sdr). Mac dev hosts that don't have UHD can skip those with
# `cmake .. -DWITH_USRP_B210=OFF`.
option(WITH_USRP_B210 "Build USRP B210 tools (requires UHD)" ON)
if (WITH_USRP_B210)
    pkg_check_modules(UHD uhd)
    if (NOT UHD_FOUND)
        message(FATAL_ERROR "WITH_USRP_B210=ON but UHD not found via pkg-config. "
                            "Install UHD (e.g. `brew install uhd` on macOS) and retry, "
                            "or rerun with -DWITH_USRP_B210=OFF.")
    endif()
endif()

# RTL-SDR (RX-only) backend. On by default, but SOFT: unlike UHD it
# auto-disables when librtlsdr is absent rather than failing the build,
# so hosts without the library (or without any SDR at all) still
# configure. simple_sat_ops can be built with UHD, RTL-SDR, or both; at
# runtime --sdr-type / auto picks the device. An RTL-SDR cannot
# transmit, so TX is disabled when one is in use.
# libusb: the UHD backend reads a device's USB serial through it to
# pick the right FPGA image for a B2xx clone before opening (UHD's own
# uhd_usrp_find() segfaults on macOS, so we can't use it). UHD depends
# on libusb, so it's normally present wherever UHD is; if it's somehow
# absent, serial-based clone detection just compiles out.
if (WITH_USRP_B210)
    pkg_check_modules(LIBUSB libusb-1.0)
endif()

# Amateur-band voice tools (ham_listen / ham_speak). They use the
# vendored, self-contained miniaudio (external/miniaudio/miniaudio.h) for
# live mic/speaker I/O, so there's no system audio library to probe --
# the only hard requirement is an SDR backend (the b210_rx_tx_core
# chain), so they live in the WITH_USRP_B210 block below. Off-switch
# only; nothing to soft-gate.
option(WITH_HAM_VOICE "Build the ham_listen / ham_speak voice tools" ON)

option(WITH_RTL_SDR "Build the RTL-SDR RX-only backend (needs librtlsdr)" ON)
# WITH_RTL_SDR is the user's request (cached). SSO_RTL_SDR_ENABLED is the
# effective state after probing librtlsdr. Keeping them separate avoids
# shadowing the cached option with a plain set() -- which would leave the
# cache reading ON while the backend is off, and risks the cache winning on a
# reconfigure. Everything that gates the backend reads the internal flag; the
# cache stays ON so the backend auto-recovers if librtlsdr later appears.
set(SSO_RTL_SDR_ENABLED OFF)
if (WITH_RTL_SDR)
    pkg_check_modules(RTLSDR librtlsdr)
    if (RTLSDR_FOUND)
        set(SSO_RTL_SDR_ENABLED ON)
    else()
        message(STATUS "librtlsdr not found; RTL-SDR backend disabled. "
                       "Install librtlsdr to enable it, or pass "
                       "-DWITH_RTL_SDR=OFF to silence this note.")
    endif()
endif()

# sso_core: small set of helpers used by every operator/viewer-aware
# tool plus the audit log. Pure POSIX; builds on every host. Pulled
# in via target_link_sso_core() rather than a SHARED lib so the build
# stays single-binary-per-target.
set(SSO_CORE_SOURCES
    src/ipc/sso_paths.c
    src/ipc/sso_audit.c
    src/ipc/sso_action_log.c
    src/ipc/sso_ipc_paths.c
    src/ipc/sso_dirwatch.c
    src/ipc/sso_ipc_codec.c
    src/ipc/sso_base64.c
    src/ipc/pass_schedule.c
    src/ipc/sso_ipc_server.c
    src/ipc/sso_ipc_client.c
    src/ipc/ipc_fill.c
    src/ipc/sso_operator.c)
function(target_link_sso_core target)
    target_sources(${target} PRIVATE ${SSO_CORE_SOURCES})
    # sso_audit.c spawns a writer pthread to keep the producer side
    # non-blocking. Apple libSystem provides pthread implicitly; Linux
    # needs -lpthread. CMake's Threads::Threads handles both.
    target_link_libraries(${target} PRIVATE Threads::Threads)
endfunction()

# Built-target accumulator. Every successfully-added target is appended
# here so the `install` line at the bottom doesn't reference targets the
# host couldn't build.
set(SSO_TARGETS)

# ----- Always buildable (no external libs) ----------------------------------

# Unit tests live in unit_tests/. Each *_selftest.c emits TAP
# (Test Anything Protocol) via unit_tests/tap.h, so the runner can
# parse per-assertion pass/fail without each test reinventing the
# wheel. tap.h is shared via the include path below.
set(UNIT_TESTS_INCLUDE ${CMAKE_SOURCE_DIR}/unit_tests)

# RS self-test: validates rs.c against reed_solomon_ccsds known vectors
add_executable(rs_selftest unit_tests/rs_selftest.c src/proto/rs.c)
target_include_directories(rs_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS rs_selftest)

# T/R switch finder self-test: points tr_switch_scan at fake /sys and
# /dev trees under /tmp to check which ports it picks out, and covers the
# state file that remembers the board between runs. Touches no hardware;
# the probe half (tr_switch_open_detected) needs the real thing and is
# not covered.
add_executable(tr_switch_find_selftest
               unit_tests/tr_switch_find_selftest.c
               src/hw/tr_switch_find.c src/hw/tr_switch.c src/ipc/sso_paths.c)
target_include_directories(tr_switch_find_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS tr_switch_find_selftest)

# Antenna rotator self-test: covers the pure math helpers in
# antenna_rotator.c (wrap_to_pm180, accumulate_unwrapped,
# home_unwrapped_target, to_mech_coords). No serial/UHD/ncurses deps;
# builds on every host.
add_executable(antenna_rotator_selftest
               unit_tests/antenna_rotator_selftest.c src/hw/antenna_rotator.c)
target_include_directories(antenna_rotator_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(antenna_rotator_selftest PRIVATE m)
list(APPEND SSO_TARGETS antenna_rotator_selftest)

# Pursuit-tracking self-test: closed-form mock sat tracks exercising
# the whole-pass planner in src/orbit/pursuit.c (no SGP4 / rotator
# dependency). See ~/.claude/plans/let-s-implement-a-decode-dynamic-newt.md.
add_executable(pursuit_selftest
               unit_tests/pursuit_selftest.c src/orbit/pursuit.c)
target_include_directories(pursuit_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(pursuit_selftest PRIVATE m)
list(APPEND SSO_TARGETS pursuit_selftest)

# TLE CSV self-test: round-trips Celestrak OMM CSV through
# tle_path_resolve and audits the resulting 3-line TLE. Pure POSIX,
# no external library deps.
add_executable(tle_csv_selftest
               unit_tests/tle_csv_selftest.c src/orbit/tle_csv.c)
target_include_directories(tle_csv_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(tle_csv_selftest PRIVATE m)
list(APPEND SSO_TARGETS tle_csv_selftest)

# NovAtel BESTXYZA parser self-test: the team's example log checked
# against their Python field values, plus the GPS-week/seconds epoch,
# the message CRC, and the wrapper / corruption paths. Pure POSIX.
add_executable(bestxyz_selftest
               unit_tests/bestxyz_selftest.c src/orbit/bestxyz.c)
target_include_directories(bestxyz_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(bestxyz_selftest PRIVATE m)
list(APPEND SSO_TARGETS bestxyz_selftest)

# NovAtel TIMEA parser self-test (src/orbit/bestxyz.c): clock offset, leap
# seconds, CRC on a genuine log, and a receiver-produced cross-check that the
# GPS->UTC conversion subtracts the leap seconds in the right direction.
add_executable(timea_selftest
               unit_tests/timea_selftest.c src/orbit/bestxyz.c)
target_include_directories(timea_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(timea_selftest PRIVATE m)
list(APPEND SSO_TARGETS timea_selftest)

# Short-arc least-squares orbit fit (src/orbit/shortarc.c): synthetic-arc
# recovery + velocity-tightening, since real data has no closely-spaced fixes.
add_executable(shortarc_selftest
               unit_tests/shortarc_selftest.c src/orbit/shortarc.c)
target_include_directories(shortarc_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(shortarc_selftest PRIVATE m)
list(APPEND SSO_TARGETS shortarc_selftest)

# OEM (CCSDS Orbit Ephemeris Message) parser + sampler self-test: the text
# parse (meta, ephemeris, Gregorian->Julian dates, error paths) and the
# Hermite interpolation / two-body extrapolation in oem_sample_at.
add_executable(oem_selftest
               unit_tests/oem_selftest.c src/orbit/oem.c)
target_include_directories(oem_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(oem_selftest PRIVATE m)
list(APPEND SSO_TARGETS oem_selftest)

# Agenda-line self-test: the shared inline-comment rule (agenda_line.c)
# that simple_sat_ops (transmit) and agenda_check (audit) both use to
# split a telecommand from a trailing '#' comment. Pure POSIX.
add_executable(agenda_line_selftest
               unit_tests/agenda_line_selftest.c src/proto/agenda_line.c)
target_include_directories(agenda_line_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS agenda_line_selftest)

# GNSS fragment reassembly self-test: the prefix test, since/until time-spec
# parser, and multi-packet stitching that gnss_opm / gnss_reports share.
# Pulls only the two header sizes from beacon_cts1.h; no extra link.
add_executable(gnss_frag_selftest
               unit_tests/gnss_frag_selftest.c src/proto/gnss_frag.c)
target_include_directories(gnss_frag_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS gnss_frag_selftest)

# Bulk-download self-test: reading a downlinked file's true length out of the
# satellite's log lines, and telling a real chunk offset from a bit-flipped one.
# Both feed the missing-packet lists in mpi_reconstruct and mpi_viewer.
add_executable(bulk_size_selftest
               unit_tests/bulk_size_selftest.c src/proto/bulk_size.c)
target_include_directories(bulk_size_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS bulk_size_selftest)

# ADCS SD-card log self-test: reading a log's header, frame layout and record
# times, and telling a chunk of a log from a chunk of anything else by its
# record schedule. Feeds the attitudes the viewers' globe draws.
add_executable(adcs_sdlog_selftest
               unit_tests/adcs_sdlog_selftest.c src/proto/adcs_sdlog.c)
target_include_directories(adcs_sdlog_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(adcs_sdlog_selftest PRIVATE m)
list(APPEND SSO_TARGETS adcs_sdlog_selftest)

# Boom-camera JPEG decode self-test: sentence parsing, gap/partial recovery,
# retransmit dedup, out-of-order placement (shared by cam_reconstruct and
# packet_browser's "save camera JPEG").
add_executable(cam_jpeg_selftest
               unit_tests/cam_jpeg_selftest.c utils/cam_jpeg.c)
target_include_directories(cam_jpeg_selftest PRIVATE ${UNIT_TESTS_INCLUDE} utils)
list(APPEND SSO_TARGETS cam_jpeg_selftest)

# ADCS magnetometer helper self-test: the JSON field-vector parse (the
# measured and IGRF-model fields share a shape), the |B| magnitude, the
# TLE-epoch -> unix-ms conversion, and the closest-epoch search -- the pure
# pieces mag_reports builds on.
add_executable(adcs_mag_selftest
               unit_tests/adcs_mag_selftest.c src/proto/adcs_mag.c)
target_include_directories(adcs_mag_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(adcs_mag_selftest PRIVATE m)
list(APPEND SSO_TARGETS adcs_mag_selftest)

# ASM search self-test: asm_find_best(), the sliding-window Hamming-distance
# scan every demodulator uses to lock onto the AX100 sync marker. Golden cases
# pin the wire bit order and selection rule; a brute-force oracle backs a
# randomized differential run. Pure DSP, no extra link.
add_executable(asm_search_selftest
               unit_tests/asm_search_selftest.c src/dsp/asm_search.c)
target_include_directories(asm_search_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS asm_search_selftest)

# Telecommand-lint self-test: the firmware-derived agenda linter
# (tcmd_lint.c + the generated tcmd_spec.c table) shared by agenda_check
# and simple_sat_ops. Pure POSIX.
add_executable(tcmd_lint_selftest
               unit_tests/tcmd_lint_selftest.c src/proto/tcmd_lint.c
               src/proto/tcmd_spec.c src/proto/agenda_line.c
               src/proto/sso_pseudo.c)
target_include_directories(tcmd_lint_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS tcmd_lint_selftest)

# SSO+ pseudo-command self-test: the expander/registry (sso_pseudo.c) that
# simple_sat_ops expands at TX time, plus a round-trip that the expansion
# lints clean (so it links the linter + spec + agenda_line too). Pure POSIX.
add_executable(sso_pseudo_selftest
               unit_tests/sso_pseudo_selftest.c src/proto/sso_pseudo.c
               src/proto/tcmd_lint.c src/proto/tcmd_spec.c src/proto/agenda_line.c)
target_include_directories(sso_pseudo_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS sso_pseudo_selftest)

# argparse self-test: the dual-mode parse_args() convention
# (src/cli/argparse.h). Header-only, so the test compiles on its own.
# Pure POSIX.
add_executable(argparse_selftest
               unit_tests/argparse_selftest.c)
target_include_directories(argparse_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS argparse_selftest)

# hmac_keyfile self-test: the keyfile permission gate (exactly 0600 or
# 0640, any world/group-write bit rejected) and the hex parser that
# feeds every uplink burst's HMAC. Touches /tmp; no extra libs.
add_executable(hmac_keyfile_selftest
               unit_tests/hmac_keyfile_selftest.c src/proto/hmac_keyfile.c)
target_include_directories(hmac_keyfile_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS hmac_keyfile_selftest)

# Pass-folder lookup self-test: the Operations/<yyyymmdd>/<hhmm>LT name for
# an AOS, reuse of a folder within 10 minutes, the newest-TLE pick, and the
# TLE copy. Works in a scratch tree under $TMPDIR; no extra libs.
add_executable(pass_lookup_selftest
               unit_tests/pass_lookup_selftest.c src/control/pass_lookup.c
               src/ipc/sso_paths.c)
target_include_directories(pass_lookup_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS pass_lookup_selftest)

# Curses test runner: walks the *_selftest binaries built above (and
# any added later in this file), parses TAP from their stdout, and
# renders a collapsible group view. Requires ncurses; if not present
# the runner just isn't built.
if (NCURSES_FOUND)
    add_executable(unit_test_runner unit_tests/runner.c)
    target_include_directories(unit_test_runner PRIVATE
        ${UNIT_TESTS_INCLUDE} ${NCURSES_INCLUDE_DIRS})
    target_link_directories(unit_test_runner PRIVATE ${NCURSES_LIBRARY_DIRS})
    target_link_libraries(unit_test_runner PRIVATE ${NCURSES_LIBRARIES})
    list(APPEND SSO_TARGETS unit_test_runner)
endif()

# FM-audio preview tool: baseband WAV -> audible FM-modulated WAV
add_executable(fm_preview utils/fm_preview.c utils/wav_read.c
               src/dsp/asm_search.c src/dsp/modem.c)
target_link_libraries(fm_preview PRIVATE m)
list(APPEND SSO_TARGETS fm_preview)

# agenda_check: TC-file reviewer. Humanizes @tssent=/@tsexec= unix-ms
# values into ISO timestamps (UTC or --local-time) and flags verbatim-
# duplicate command lines. Pure POSIX core. When sgp4sdp4 is present it
# also accepts --tle <file>, propagating the first satellite (via the
# same prediction.c path next_in_queue uses) to append the sub-satellite
# lat/lon/alt at each command's execution time.
add_executable(agenda_check utils/agenda_check.c src/proto/agenda_line.c
               src/proto/tcmd_lint.c src/proto/tcmd_spec.c src/proto/sso_pseudo.c)
if (SGP4SDP4_LIB)
    target_compile_definitions(agenda_check PRIVATE WITH_SGP4SDP4)
    target_sources(agenda_check PRIVATE src/orbit/prediction.c src/orbit/oem.c)
    target_link_libraries(agenda_check PRIVATE ${SGP4SDP4_LIB} m)
endif()
list(APPEND SSO_TARGETS agenda_check)

# Beacon-cadence detector for post-pass triage of FM-demoded WAVs.
add_executable(beacon_detect utils/beacon_detect.c utils/wav_read.c
               src/dsp/biquad.c src/dsp/monitor_squelch.c)
target_link_libraries(beacon_detect PRIVATE m)
list(APPEND SSO_TARGETS beacon_detect)

# Boom-camera JPEG reconstructor: parses the START_CAM sentence stream out of a
# downloaded camera file, rebuilds the JPEG (best effort across lost packets),
# and lists the file ranges to re-download. The sentence-decode core in
# cam_jpeg.c is shared with packet_browser. C library only, except the optional
# --patch path: it reads re-downloaded packets from the packet DB, so it links
# sqlite3 and defines WITH_SQLITE3 when sqlite3 is present (the feature errors
# out at runtime otherwise, like packet_browser's DB views).
add_executable(cam_reconstruct utils/cam_reconstruct.c utils/cam_jpeg.c)
if (SQLITE3_FOUND)
    target_compile_definitions(cam_reconstruct PRIVATE WITH_SQLITE3)
    target_include_directories(cam_reconstruct PRIVATE ${SQLITE3_INCLUDE_DIRS})
    target_link_directories(cam_reconstruct PRIVATE ${SQLITE3_LIBRARY_DIRS})
    target_link_libraries(cam_reconstruct PRIVATE ${SQLITE3_LIBRARIES})
endif()
list(APPEND SSO_TARGETS cam_reconstruct)

# Shared FFT / dB / detrend / notch / zoom pipeline. Used by both the
# CLI waterfall renderer (gen_waterfall) and the interactive annotator
# (decode_inspector, which uses it to compute the spectrogram in-process
# and re-colour on the GPU rather than regenerating a PNG every time
# the operator nudges the dB range).
add_library(waterfall_core STATIC utils/waterfall_core.c)
target_include_directories(waterfall_core PUBLIC utils)
target_link_libraries(waterfall_core PUBLIC m)

# SatNOGS-style waterfall renderer: raw int16 IQ → viridis PNG.
# Self-contained — no libpng or libz dependency (stored-DEFLATE PNG +
# inlined radix-2 FFT). simple_sat_ops invokes it for `:spectrum N` and
# end-of-pass renders when an IQ sidecar is available.
add_executable(gen_waterfall utils/gen_waterfall.c src/dsp/sw_nco.c)
target_link_libraries(gen_waterfall PRIVATE waterfall_core m)
if (SNDFILE_FOUND)
    target_compile_definitions(gen_waterfall PRIVATE HAVE_SNDFILE)
    target_include_directories(gen_waterfall PRIVATE ${SNDFILE_INCLUDE_DIRS})
    target_link_directories(gen_waterfall PRIVATE ${SNDFILE_LIBRARY_DIRS})
    target_link_libraries(gen_waterfall PRIVATE ${SNDFILE_LIBRARIES})
endif()
list(APPEND SSO_TARGETS gen_waterfall)

# live_waterfall — raylib-backed real-time spectrogram viewer. Tails
# the .iq file simple_sat_ops is writing and renders a scrolling
# viridis waterfall in a tall narrow window beside the operator UI.
# Optional: skipped if raylib isn't installed.
if (RAYLIB_FOUND)
    add_executable(live_waterfall utils/live_waterfall.c)
    target_include_directories(live_waterfall PRIVATE ${RAYLIB_INCLUDE_DIRS})
    target_link_directories(live_waterfall PRIVATE ${RAYLIB_LIBRARY_DIRS})
    target_link_libraries(live_waterfall PRIVATE waterfall_core ${RAYLIB_LIBRARIES} m)
    # raylib.pc on macOS doesn't list the Cocoa / OpenGL / IOKit /
    # QuartzCore frameworks the static lib pulls in (QuartzCore since
    # raylib 6.0's GLFW). Add them explicitly on Darwin; harmless on
    # Linux where these frameworks don't exist (the find_library
    # below returns NOTFOUND-suffixed strings which we filter out).
    if (APPLE)
        target_link_libraries(live_waterfall PRIVATE
            "-framework Cocoa"
            "-framework OpenGL"
            "-framework IOKit"
            "-framework CoreVideo"
            "-framework Foundation"
            "-framework QuartzCore")
    endif()
    list(APPEND SSO_TARGETS live_waterfall)

    # decode_inspector — raylib-backed interactive viewer for offline .iq
    # captures. Lets the operator mouse-draw time × freq boxes around
    # bursts they want to feed back into rx_replay --anchor-csv.
    set(DECODE_INSPECTOR_SRCS utils/decode_inspector.c utils/pdf_writer.c
                          src/dsp/asm_search.c src/dsp/modem.c src/dsp/modem_fsk.c
                          src/dsp/modem_viterbi.c src/dsp/sw_nco.c
                          src/proto/golay24.c src/proto/rs.c
                          src/proto/csp.c)
    if (APPLE)
        # raylib/GLFW drop NSEventTypeMagnify (trackpad pinch); this
        # ObjC shim installs a global NSEvent monitor and accumulates
        # magnification into a global the C side reads each frame.
        list(APPEND DECODE_INSPECTOR_SRCS utils/pinch_macos.m)
    endif()
    add_executable(decode_inspector ${DECODE_INSPECTOR_SRCS})
    target_include_directories(decode_inspector PRIVATE ${RAYLIB_INCLUDE_DIRS})
    target_link_directories(decode_inspector PRIVATE ${RAYLIB_LIBRARY_DIRS})
    target_link_libraries(decode_inspector PRIVATE ${RAYLIB_LIBRARIES} waterfall_core m)
    if (APPLE)
        target_link_libraries(decode_inspector PRIVATE
            "-framework Cocoa"
            "-framework AppKit"
            "-framework OpenGL"
            "-framework IOKit"
            "-framework CoreVideo"
            "-framework Foundation"
            "-framework QuartzCore")
    endif()
    list(APPEND SSO_TARGETS decode_inspector)

    # mpi_viewer — raylib-backed inspector for MPI science imagery. Reconstructs
    # every MPI download from the packet DB (like mpi_reconstruct), finds the
    # 152-byte frames by their sync word, groups them into images by inner-dome
    # target voltage, and plays them back grayscale with an adjustable DN range.
    # Needs sqlite3 via packet_db.
    # The globe under the experiment list (utils/sat_globe.c, shared with
    # frontiersat_camera_viewer) propagates the DB's own TLEs with SGP4 and asks
    # sgp4sdp4 where the Sun was, hence prediction.c (and oem.c, which it calls
    # into) and the vendored library.
    add_executable(mpi_viewer utils/mpi_viewer.c utils/sat_globe.c
                   utils/sat_model.c utils/viewer_cache.c
                   utils/beacon_attitude.c src/proto/adcs_sdlog.c src/proto/bulk_size.c
                   src/proto/adcs_mag.c src/orbit/prediction.c src/orbit/oem.c
                   src/orbit/attitude.c src/beacon/beacon_cts1.c src/orbit/bestxyz.c)
    target_include_directories(mpi_viewer PRIVATE ${RAYLIB_INCLUDE_DIRS} ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(mpi_viewer PRIVATE ${RAYLIB_LIBRARY_DIRS} ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(mpi_viewer PRIVATE ${RAYLIB_LIBRARIES} ${OPENSSL_LIBRARIES}
                          ${SGP4SDP4_LIB} m)
    target_link_packet_db(mpi_viewer)
    target_link_sso_core(mpi_viewer)
    if (APPLE)
        target_link_libraries(mpi_viewer PRIVATE
            "-framework Cocoa"
            "-framework OpenGL"
            "-framework IOKit"
            "-framework CoreVideo"
            "-framework Foundation"
            "-framework QuartzCore")
    endif()
    list(APPEND SSO_TARGETS mpi_viewer)

    # frontiersat_camera_viewer — raylib-backed inspector for the boom-camera
    # pictures. Picks the camera packets out of the packet DB by the camera
    # file's sentence layout, merges every pass that downloaded the same
    # picture, decodes the JPEG (cam_jpeg.c, shared with cam_reconstruct and
    # packet_browser) and shows it. The JPEGs made on board are picked out by
    # the downloads in the command log instead, sized by the satellite's
    # replies (bulk_size.c reads those). Needs sqlite3 via packet_db.
    # The globe under the capture list is utils/sat_globe.c, shared with
    # mpi_viewer: it propagates the DB's own TLEs with SGP4 and asks sgp4sdp4
    # where the Sun was, hence prediction.c (and oem.c, which it calls into),
    # adcs_mag.c for the TLE epochs, and the vendored library.
    set(CAMERA_VIEWER_SRCS utils/frontiersat_camera_viewer.c utils/cam_jpeg.c
                           utils/sat_globe.c utils/sat_model.c utils/viewer_cache.c
                           utils/beacon_attitude.c src/proto/adcs_sdlog.c
                           src/proto/adcs_mag.c src/proto/bulk_size.c
                           src/orbit/prediction.c src/orbit/oem.c
                           src/orbit/attitude.c src/beacon/beacon_cts1.c src/orbit/bestxyz.c)
    if (APPLE)
        # Same trackpad-pinch shim decode_inspector uses: raylib/GLFW drop
        # NSEventTypeMagnify, so an NSEvent monitor collects it for us. And
        # full screen without the display changing resolution.
        list(APPEND CAMERA_VIEWER_SRCS utils/pinch_macos.m utils/fullscreen_macos.m)
    endif()
    add_executable(frontiersat_camera_viewer ${CAMERA_VIEWER_SRCS})
    target_include_directories(frontiersat_camera_viewer PRIVATE ${RAYLIB_INCLUDE_DIRS} ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(frontiersat_camera_viewer PRIVATE ${RAYLIB_LIBRARY_DIRS} ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(frontiersat_camera_viewer PRIVATE ${RAYLIB_LIBRARIES} ${OPENSSL_LIBRARIES}
                          ${SGP4SDP4_LIB} m)
    target_link_packet_db(frontiersat_camera_viewer)
    target_link_sso_core(frontiersat_camera_viewer)
    if (APPLE)
        target_link_libraries(frontiersat_camera_viewer PRIVATE
            "-framework Cocoa"
            "-framework AppKit"
            "-framework OpenGL"
            "-framework IOKit"
            "-framework CoreVideo"
            "-framework Foundation"
            "-framework QuartzCore")
    endif()
    list(APPEND SSO_TARGETS frontiersat_camera_viewer)

    # beacon_attitude selftest: the two viewers' attitude loader over a
    # scratch packet DB of real beacons -- above all that a stored beacon
    # blob v5+ sends back as history is dated when it was made, and that a
    # copy of one also heard live is dropped. Here because the loader's
    # header reaches raylib's through sat_globe.h.
    if (SQLITE3_FOUND)
        add_executable(beacon_attitude_selftest unit_tests/beacon_attitude_selftest.c
                       utils/beacon_attitude.c utils/viewer_cache.c src/ipc/sso_paths.c
                       src/proto/adcs_sdlog.c src/proto/bulk_size.c src/orbit/attitude.c
                       src/beacon/beacon_cts1.c src/orbit/bestxyz.c)
        target_include_directories(beacon_attitude_selftest PRIVATE
            ${UNIT_TESTS_INCLUDE} ${CMAKE_SOURCE_DIR}/utils ${RAYLIB_INCLUDE_DIRS}
            ${SQLITE3_INCLUDE_DIRS})
        target_link_directories(beacon_attitude_selftest PRIVATE ${SQLITE3_LIBRARY_DIRS})
        target_link_libraries(beacon_attitude_selftest PRIVATE ${SQLITE3_LIBRARIES}
                              ${SGP4SDP4_LIB} m)
        list(APPEND SSO_TARGETS beacon_attitude_selftest)
    endif()

    # telemetry_browser — raylib-backed time-series plotter over the
    # beacons in the packet DB, the satellite's own and the extended
    # (blob) one. beacon_series.c is the catalogue of which telemetry
    # field sits where in a beacon; beacon_cts1.c reads the packets.
    # Needs sqlite3 via packet_db, and no orbit maths at all.
    add_executable(telemetry_browser utils/telemetry_browser.c
                   src/beacon/beacon_cts1.c src/orbit/bestxyz.c src/beacon/beacon_series.c)
    target_include_directories(telemetry_browser PRIVATE
        ${RAYLIB_INCLUDE_DIRS} ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(telemetry_browser PRIVATE
        ${RAYLIB_LIBRARY_DIRS} ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(telemetry_browser PRIVATE
        ${RAYLIB_LIBRARIES} ${OPENSSL_LIBRARIES} m)
    target_link_packet_db(telemetry_browser)
    target_link_sso_core(telemetry_browser)
    if (APPLE)
        target_link_libraries(telemetry_browser PRIVATE
            "-framework Cocoa"
            "-framework AppKit"
            "-framework OpenGL"
            "-framework IOKit"
            "-framework CoreVideo"
            "-framework Foundation"
            "-framework QuartzCore")
    endif()
    list(APPEND SSO_TARGETS telemetry_browser)
else()
    message(STATUS "raylib not found via pkg-config; live_waterfall + decode_inspector + mpi_viewer + frontiersat_camera_viewer + telemetry_browser skipped.")
endif()

# Selftest for the IQ-domain demods (modem_iq.c, modem_viterbi.c).
# Synthesizes CPFSK + optional AWGN, round-trips through both chains,
# and A/B-checks against modem_pcm16_to_bits on the FM-discriminated
# equivalent.
add_executable(modem_iq_selftest unit_tests/modem_iq_selftest.c
               src/dsp/asm_search.c src/dsp/modem.c src/dsp/modem_fsk.c
               src/dsp/modem_iq.c src/dsp/modem_viterbi.c)
target_include_directories(modem_iq_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(modem_iq_selftest PRIVATE m)
list(APPEND SSO_TARGETS modem_iq_selftest)

# FSK demod self-test: pins the modem_fsk refactor (per-stage helpers +
# the new modem_fsk_iq_to_bits_diag entry point) on a synthetic MSK
# frame. Same .c links as modem_iq_selftest since modem_fsk depends on
# modem.h.
add_executable(modem_fsk_selftest unit_tests/modem_fsk_selftest.c
               src/dsp/asm_search.c src/dsp/modem.c src/dsp/modem_fsk.c)
target_include_directories(modem_fsk_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(modem_fsk_selftest PRIVATE m)
list(APPEND SSO_TARGETS modem_fsk_selftest)

# Software-Doppler NCO selftest. Runs without UHD — the NCO is the
# DSP core, extracted so it can be exercised on synthesised IQ.
add_executable(sw_nco_selftest unit_tests/sw_nco_selftest.c
               src/dsp/sw_nco.c)
target_include_directories(sw_nco_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(sw_nco_selftest PRIVATE m)
list(APPEND SSO_TARGETS sw_nco_selftest)

# FM modulator + ramp selftest (src/dsp/fm_mod.c). Pure DSP, no UHD/audio.
add_executable(fm_mod_selftest unit_tests/fm_mod_selftest.c
               src/dsp/fm_mod.c)
target_include_directories(fm_mod_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(fm_mod_selftest PRIVATE m)
list(APPEND SSO_TARGETS fm_mod_selftest)

# Per-frame RMS->dBFS selftest (src/dsp/frame_rssi.c), the rx_replay
# --forensics-report "rssi" field. Textbook dB values as the oracle.
add_executable(frame_rssi_selftest unit_tests/frame_rssi_selftest.c
               src/dsp/frame_rssi.c)
target_include_directories(frame_rssi_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(frame_rssi_selftest PRIVATE m)
list(APPEND SSO_TARGETS frame_rssi_selftest)

# FM discriminator kernel selftest (src/dsp/fm_demod.h). Header-only, pure
# DSP: the atan2 discriminator + int16 scaling shared by the RX core and the
# capture tool. Analytic tone oracle, no UHD/audio.
add_executable(fm_demod_selftest unit_tests/fm_demod_selftest.c)
target_include_directories(fm_demod_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(fm_demod_selftest PRIVATE m)
list(APPEND SSO_TARGETS fm_demod_selftest)

# Linear upsampler selftest (src/dsp/resample.c). Pure DSP.
add_executable(resample_selftest unit_tests/resample_selftest.c
               src/dsp/resample.c)
target_include_directories(resample_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(resample_selftest PRIVATE m)
list(APPEND SSO_TARGETS resample_selftest)

# CTS1 beacon parser selftest. Audits every byte offset, enum mapping,
# and length-anchored sniff in beacon_cts1.c. The flight firmware is
# pinned at sat-1-rc3; a silent regression here shows up as wrong
# fields on the operator panel during a pass.
add_executable(beacon_cts1_selftest unit_tests/beacon_cts1_selftest.c
               src/beacon/beacon_cts1.c src/orbit/bestxyz.c)
target_include_directories(beacon_cts1_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(beacon_cts1_selftest PRIVATE m)
list(APPEND SSO_TARGETS beacon_cts1_selftest)

# Telemetry-field catalogue selftest (src/beacon/beacon_series.c): which
# field sits where in a beacon, what unit it comes out in, and which
# values mean "no reading". telemetry_browser plots whatever this table
# says, so a wrong offset draws a wrong curve with nothing to give it
# away. Checked against the same real extended beacon.
add_executable(beacon_series_selftest unit_tests/beacon_series_selftest.c
               src/beacon/beacon_series.c src/beacon/beacon_cts1.c src/orbit/bestxyz.c)
target_include_directories(beacon_series_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(beacon_series_selftest PRIVATE m)
list(APPEND SSO_TARGETS beacon_series_selftest)

# Pointing-geometry selftest (src/orbit/attitude.c): the orbit frame, the
# body axes the ADCS's three angles put it in, and where the nadir face's
# look meets the ground. The viewers draw a line to that point, so a sign
# error here draws a confident line at the wrong place on the Earth.
# Round-trips the geodetic conversion against sgp4sdp4's own inverse.
add_executable(attitude_selftest unit_tests/attitude_selftest.c
               src/orbit/attitude.c)
target_include_directories(attitude_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(attitude_selftest PRIVATE ${SGP4SDP4_LIB} m)
list(APPEND SSO_TARGETS attitude_selftest)

# Operator keyboard table selftest. Links only keybindings.c; the kb_act_*
# action bodies (which would drag in tracking / SDR / ncurses) are stubbed in
# the test itself, so this exercises the table integrity + dispatch lock
# gating without the operator stack. See unit_tests/keybindings_selftest.c.
add_executable(keybindings_selftest unit_tests/keybindings_selftest.c
               src/ui/keybindings.c)
target_include_directories(keybindings_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS keybindings_selftest)

# CSP v1 header codec + CRC32 selftest. Pins the 32-bit wire layout
# byte-for-byte, exhaustively round-trips {min,max}^6 corner combos,
# and audits csp_crc32_zlib against IEEE 802.3 reference vectors.
add_executable(csp_selftest unit_tests/csp_selftest.c src/proto/csp.c)
target_include_directories(csp_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS csp_selftest)

# Golay(24,12) coder selftest. Pins the systematic layout and the
# published weight enumerator / d_min=8 of the extended Golay code (an
# external oracle for the generator matrix), then checks correction of
# 1-3 bit errors and rejection of 4-bit errors at the radius boundary
# ax100_selftest leaves untested.
add_executable(golay24_selftest unit_tests/golay24_selftest.c src/proto/golay24.c)
target_include_directories(golay24_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS golay24_selftest)

# sso_ipc codec selftest. Round-trips the newline-JSON wire format every
# operator/viewer link rides on (encode -> decode across event types,
# escaping, the RX-panel + roster blocks, and the decoder's tolerance of
# unknown / malformed input). Links only the codec TU — no socket.
add_executable(sso_ipc_codec_selftest
               unit_tests/sso_ipc_codec_selftest.c src/ipc/sso_ipc_codec.c)
target_include_directories(sso_ipc_codec_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(sso_ipc_codec_selftest PRIVATE m)
list(APPEND SSO_TARGETS sso_ipc_codec_selftest)

# base64 selftest. RFC 4648 golden vectors (external oracle) + round-trip +
# malformed-input rejection for the codec that carries live audio on the wire.
add_executable(base64_selftest
               unit_tests/base64_selftest.c src/ipc/sso_base64.c)
target_include_directories(base64_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS base64_selftest)

# Per-pass actions.log selftest: line format, holding startup lines until
# the pass folder exists, and folder moves. See src/ipc/sso_action_log.c.
add_executable(action_log_selftest
               unit_tests/action_log_selftest.c src/ipc/sso_action_log.c)
target_include_directories(action_log_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(action_log_selftest PRIVATE Threads::Threads)
list(APPEND SSO_TARGETS action_log_selftest)

# Ogg/Vorbis streaming-encoder selftest. Pins the "OggS" magic and decodes
# the encoder's own bytes back through libsndfile (round-trip oracle). Builds
# without libsndfile too (exercises the stub paths); HAVE_SNDFILE turns on
# the real encode + decode oracle.
add_executable(ogg_stream_selftest
               unit_tests/ogg_stream_selftest.c src/audio/ogg_stream.c)
target_include_directories(ogg_stream_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(ogg_stream_selftest PRIVATE m)
if (SNDFILE_FOUND)
    target_compile_definitions(ogg_stream_selftest PRIVATE HAVE_SNDFILE)
    target_include_directories(ogg_stream_selftest PRIVATE ${SNDFILE_INCLUDE_DIRS})
    target_link_directories(ogg_stream_selftest PRIVATE ${SNDFILE_LIBRARY_DIRS})
    target_link_libraries(ogg_stream_selftest PRIVATE ${SNDFILE_LIBRARIES})
endif()
list(APPEND SSO_TARGETS ogg_stream_selftest)

# pass_schedule codec selftest. Round-trips the {"t":"passes"} upcoming-passes
# wire format the --viewer-stream relay emits and the standalone viewer reads.
add_executable(pass_schedule_selftest
               unit_tests/pass_schedule_selftest.c src/ipc/pass_schedule.c)
target_include_directories(pass_schedule_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(pass_schedule_selftest PRIVATE m)
list(APPEND SSO_TARGETS pass_schedule_selftest)

# ipc_fill selftest. Pins the prediction -> STATE field mapping shared by
# the operator broadcast and the --viewer-stream relay: a known
# prediction_t fills the matching event fields, and the source / rotator
# fields it deliberately leaves alone stay untouched. Links the fill TU +
# the codec (to confirm the filled event encodes), no socket, no ncurses.
add_executable(ipc_fill_selftest
               unit_tests/ipc_fill_selftest.c
               src/ipc/ipc_fill.c src/ipc/sso_ipc_codec.c)
target_include_directories(ipc_fill_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(ipc_fill_selftest PRIVATE m)
list(APPEND SSO_TARGETS ipc_fill_selftest)

# Bandpass biquad selftest. Pins the RBJ-cookbook coefficients, peak
# gain at f0, DC + Nyquist nulls, stopband attenuation, impulse-decay
# stability, Q < 0.5 floor, and cascade-deepens-stopband behaviour.
add_executable(biquad_selftest unit_tests/biquad_selftest.c src/dsp/biquad.c)
target_include_directories(biquad_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(biquad_selftest PRIVATE m)
list(APPEND SSO_TARGETS biquad_selftest)

add_executable(ui_textfield_selftest
               unit_tests/ui_textfield_selftest.c src/ui/ui_textfield.c)
target_include_directories(ui_textfield_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS ui_textfield_selftest)

# Compact duration / age formatters for the predictions panel
# ("next pass (in 1h 2m)" and "epoch age 3mo 5d"). Golden strings plus a
# parse-back oracle and truncation-safety sweep. Pure C, no ncurses.
add_executable(duration_fmt_selftest
               unit_tests/duration_fmt_selftest.c src/ui/duration_fmt.c)
target_include_directories(duration_fmt_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS duration_fmt_selftest)

# Width-limited "..." clip used by the TX-log panel + auto-tcmd modal so a
# long command shows a truncation marker instead of vanishing (issue #56).
# Golden boundary cases, a reconstruct oracle sweep, and a buffer guard.
# Pure C, no ncurses.
add_executable(clip_ellipsis_selftest
               unit_tests/clip_ellipsis_selftest.c src/ui/ui_text.c)
target_include_directories(clip_ellipsis_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS clip_ellipsis_selftest)

# The SatNOGS hour caches satnogs_passes and mission_planner read: real
# cache rows, the re-listing rules at their boundaries, the request tally,
# and the background lister against a stand-in script. Pure C.
add_executable(satnogs_cache_selftest
               unit_tests/satnogs_cache_selftest.c src/ipc/satnogs_cache.c)
target_include_directories(satnogs_cache_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
list(APPEND SSO_TARGETS satnogs_cache_selftest)

# The mission planner's model, plan file and agenda layout (src/plan).
# Pure C; the checks add the telecommand linter.
set(PLAN_CORE_SOURCES
    src/plan/plan.c src/plan/plan_kinds.c src/plan/plan_kinds_ops.c
    src/plan/plan_io.c src/plan/plan_export.c)
# The checks: the agenda rules, the subsystem walk, the blob catalogue and
# the telecommand linter they build on.
set(PLAN_CHECK_SOURCES
    src/plan/blob_catalog.c src/plan/plan_check.c src/plan/plan_sim.c
    src/proto/agenda_line.c src/proto/tcmd_lint.c src/proto/tcmd_spec.c src/proto/sso_pseudo.c)

# The agenda layout against three agendas the team flew and their
# template CSV: tables printed back byte for byte, bodies expanded to the
# same lines in the team tool's order, the CSV round trip, and the plan kept
# in the agenda's comments (held commands checked with the linter).
add_executable(plan_export_selftest unit_tests/plan_export_selftest.c ${PLAN_CORE_SOURCES}
               ${PLAN_CHECK_SOURCES})
target_include_directories(plan_export_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_compile_definitions(plan_export_selftest PRIVATE
    FIXTURE_DIR="${CMAKE_SOURCE_DIR}/unit_tests/fixtures")
target_link_libraries(plan_export_selftest PRIVATE m)
list(APPEND SSO_TARGETS plan_export_selftest)

# The activity builders against what the team flew: the whole 2026-09-17
# agenda rebuilt from activities, the 2026-10-28 MPI pitch scan and the
# 2026-10-10 GNSS firehose as sent_tcmd recorded them; the value parsers.
add_executable(plan_selftest unit_tests/plan_selftest.c ${PLAN_CORE_SOURCES})
target_include_directories(plan_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_compile_definitions(plan_selftest PRIVATE
    FIXTURE_DIR="${CMAKE_SOURCE_DIR}/unit_tests/fixtures")
target_link_libraries(plan_selftest PRIVATE m)
list(APPEND SSO_TARGETS plan_selftest)

# The agenda checks and the subsystem walk: each firmware limit just inside
# and just outside, each fault alone in a clean agenda, and two agendas
# the team flew coming through without errors.
add_executable(plan_check_selftest unit_tests/plan_check_selftest.c
               ${PLAN_CORE_SOURCES} ${PLAN_CHECK_SOURCES})
target_include_directories(plan_check_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_compile_definitions(plan_check_selftest PRIVATE
    FIXTURE_DIR="${CMAKE_SOURCE_DIR}/unit_tests/fixtures")
target_link_libraries(plan_check_selftest PRIVATE m)
list(APPEND SSO_TARGETS plan_check_selftest)

# The review picture: its refusals, the telecommand column's 96-character
# cap, one line per finding up to 20, the same bytes for the same plan.
# The stb libraries it draws with (TrueType text, PNG) are someone else's
# code: built as they are, warnings off.
set_source_files_properties(src/third_party/stb/stb_impl.c PROPERTIES COMPILE_OPTIONS -w)
add_executable(plan_summary_selftest unit_tests/plan_summary_selftest.c
               ${PLAN_CORE_SOURCES} ${PLAN_CHECK_SOURCES} src/plan/plan_summary.c
               src/third_party/stb/stb_impl.c)
target_include_directories(plan_summary_selftest PRIVATE ${UNIT_TESTS_INCLUDE}
                           src/third_party/stb)
target_link_libraries(plan_summary_selftest PRIVATE m)
list(APPEND SSO_TARGETS plan_summary_selftest)

# FIR decimator selftest. Audits constructor validation, accessors,
# DC unity gain, passband transparency, anti-alias rejection (> 30 dB
# in the would-alias stopband), decimation-ratio output count, and
# state continuity across split push() calls.
add_executable(fir_decim_selftest unit_tests/fir_decim_selftest.c
               src/dsp/fir_decim.c)
target_include_directories(fir_decim_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(fir_decim_selftest PRIVATE m)
list(APPEND SSO_TARGETS fir_decim_selftest)

# Carrier-presence squelch selftest. Pins init defaults, the state-
# machine transitions (OFF / AUTO_BOOTSTRAPPING → AUTO_ENGAGED / FIXED),
# pass-through behaviour, hold timer, status-string format, and in-/
# out- buffer aliasing.
add_executable(monitor_squelch_selftest
               unit_tests/monitor_squelch_selftest.c
               src/dsp/monitor_squelch.c src/dsp/biquad.c)
target_include_directories(monitor_squelch_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(monitor_squelch_selftest PRIVATE m)
list(APPEND SSO_TARGETS monitor_squelch_selftest)

# Broadband-burst detector selftest. Synthesises CW vs wideband noise
# inputs through iq_burst and checks bright_bins lands in the right
# bands (narrow signals → few bins, wideband → many).
add_executable(iq_burst_selftest unit_tests/iq_burst_selftest.c
               src/dsp/iq_burst.c)
target_include_directories(iq_burst_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
target_link_libraries(iq_burst_selftest PRIVATE m)
list(APPEND SSO_TARGETS iq_burst_selftest)

# packet_db selftest. Exercises schema creation, V4 migrations, insert
# validation, dedup tuple, NaN-to-NULL mapping, register_tle
# idempotency, and run_id format. Needs OpenSSL (sha1 of payloads) +
# sqlite3 (the storage backend itself); test also links sqlite3
# directly to audit row content via independent connections.
if (OPENSSL_FOUND AND SQLITE3_FOUND)
    # target_link_packet_db handles sqlite3 + the WITH_SQLITE3 define
    # and source. The selftest also calls sqlite3_open_v2 directly via
    # the public headers to audit row content on a separate connection,
    # which is why we still include SQLITE3_INCLUDE_DIRS explicitly.
    add_executable(packet_db_selftest unit_tests/packet_db_selftest.c)
    target_include_directories(packet_db_selftest PRIVATE
        ${UNIT_TESTS_INCLUDE}
        ${OPENSSL_INCLUDE_DIRS} ${SQLITE3_INCLUDE_DIRS})
    target_link_directories(packet_db_selftest PRIVATE
        ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(packet_db_selftest PRIVATE
        ${OPENSSL_LIBRARIES} m Threads::Threads)
    target_link_packet_db(packet_db_selftest)
    target_link_sso_core(packet_db_selftest)
    list(APPEND SSO_TARGETS packet_db_selftest)

    # The mission planner's status digest against a database written by
    # packet_db.c and SatNOGS caches laid out as the lister writes them:
    # the 24-hour edge, bad beacons kept out, a reboot, the newest beacon
    # per source, observations counted once across hour and day caches.
    if (SQLITE3_FOUND)
        add_executable(plan_status_selftest unit_tests/plan_status_selftest.c
                       src/plan/plan_status.c ${PLAN_CORE_SOURCES} ${PLAN_CHECK_SOURCES}
                       src/beacon/beacon_cts1.c src/beacon/beacon_series.c src/orbit/bestxyz.c
                       src/ipc/satnogs_cache.c)
        target_include_directories(plan_status_selftest PRIVATE
            ${UNIT_TESTS_INCLUDE} ${OPENSSL_INCLUDE_DIRS})
        target_link_directories(plan_status_selftest PRIVATE ${OPENSSL_LIBRARY_DIRS})
        target_link_libraries(plan_status_selftest PRIVATE ${OPENSSL_LIBRARIES} m Threads::Threads)
        target_link_packet_db(plan_status_selftest)
        target_link_sso_core(plan_status_selftest)
        list(APPEND SSO_TARGETS plan_status_selftest)
    endif()
endif()

# viewer_cache selftest: the cache file mpi_viewer and
# frontiersat_camera_viewer keep -- above all, that a cache for another
# database, a replaced database, a damaged file or an unfinished write never
# reads as a good cache.
if (SQLITE3_FOUND)
    add_executable(viewer_cache_selftest unit_tests/viewer_cache_selftest.c
                   utils/viewer_cache.c src/ipc/sso_paths.c)
    target_include_directories(viewer_cache_selftest PRIVATE
        ${UNIT_TESTS_INCLUDE} ${CMAKE_SOURCE_DIR}/utils ${SQLITE3_INCLUDE_DIRS})
    target_link_directories(viewer_cache_selftest PRIVATE ${SQLITE3_LIBRARY_DIRS})
    target_link_libraries(viewer_cache_selftest PRIVATE ${SQLITE3_LIBRARIES})
    list(APPEND SSO_TARGETS viewer_cache_selftest)
endif()

# ----- Optional: OpenSSL-dependent (libcrypto) ------------------------------

if (OPENSSL_FOUND)
    # Uplink test tool: builds CSP + AX100 frame, optionally modulates to WAV
    add_executable(uplink_test apps/uplink_test.c
                   src/proto/csp.c src/proto/golay24.c src/proto/ax100.c
                   src/proto/rs.c src/proto/hmac_keyfile.c src/dsp/asm_search.c src/dsp/modem.c)
    target_include_directories(uplink_test PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(uplink_test PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(uplink_test PRIVATE ${OPENSSL_LIBRARIES} m)
    list(APPEND SSO_TARGETS uplink_test)

    # Offline AX100 frame decoder: WAV/RAW -> demod -> ax100_unframe -> CSP
    add_executable(rx_decode utils/rx_decode.c utils/wav_read.c
                   src/dsp/asm_search.c src/dsp/modem.c src/dsp/modem_fsk.c
                   src/dsp/modem_iq.c src/dsp/modem_viterbi.c
                   src/proto/ax100.c src/proto/rs.c src/proto/golay24.c
                   src/proto/csp.c src/proto/hmac_keyfile.c
                   src/beacon/beacon_cts1.c src/orbit/bestxyz.c src/pipeline/decode_loop.c)
    target_include_directories(rx_decode PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(rx_decode PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(rx_decode PRIVATE ${OPENSSL_LIBRARIES} m)
    target_link_packet_db(rx_decode)
    target_link_sso_core(rx_decode)
    list(APPEND SSO_TARGETS rx_decode)

    # Non-interactive query CLI over the packet DB.
    add_executable(packet_query utils/packet_query.c)
    target_include_directories(packet_query PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(packet_query PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(packet_query PRIVATE ${OPENSSL_LIBRARIES} m)
    target_link_packet_db(packet_query)
    target_link_sso_core(packet_query)
    list(APPEND SSO_TARGETS packet_query)

    # File the DB's "unknown" rows under the packet types the decoder knows
    # now (cts1_classify), since re-decoding never replaces a stored row.
    add_executable(packet_refile utils/packet_refile.c src/beacon/beacon_cts1.c
                   src/orbit/bestxyz.c src/proto/gnss_frag.c)
    target_include_directories(packet_refile PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(packet_refile PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(packet_refile PRIVATE ${OPENSSL_LIBRARIES} m)
    target_link_packet_db(packet_refile)
    target_link_sso_core(packet_refile)
    list(APPEND SSO_TARGETS packet_refile)

    # Reassemble + CRC-check the GNSS telecommand responses (NovAtel logs).
    add_executable(gnss_reports utils/gnss_reports.c src/orbit/bestxyz.c src/proto/gnss_frag.c)
    target_include_directories(gnss_reports PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(gnss_reports PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(gnss_reports PRIVATE ${OPENSSL_LIBRARIES} m)
    target_link_packet_db(gnss_reports)
    target_link_sso_core(gnss_reports)
    list(APPEND SSO_TARGETS gnss_reports)

    # List the GNSS ring blob's downlinked BESTXYZB fixes (packet type 0x30)
    # and compare each with SGP4 from the TLE in force.
    add_executable(gnss_ring utils/gnss_ring.c src/orbit/bestxyz.c src/proto/gnss_frag.c
                   src/orbit/prediction.c src/orbit/oem.c)
    target_include_directories(gnss_ring PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(gnss_ring PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(gnss_ring PRIVATE ${OPENSSL_LIBRARIES} ${SGP4SDP4_LIB} m)
    target_link_packet_db(gnss_ring)
    target_link_sso_core(gnss_ring)
    list(APPEND SSO_TARGETS gnss_ring)

    # Reassemble an MPI science-data file from its bulk_file packets, the MPI
    # counterpart to cam_reconstruct and gnss_reports. gnss_frag.c is reused for
    # the shared --since/--until time-spec parsing.
    add_executable(mpi_reconstruct utils/mpi_reconstruct.c src/proto/gnss_frag.c
                   src/proto/bulk_size.c)
    target_include_directories(mpi_reconstruct PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(mpi_reconstruct PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(mpi_reconstruct PRIVATE ${OPENSSL_LIBRARIES} m)
    target_link_packet_db(mpi_reconstruct)
    target_link_sso_core(mpi_reconstruct)
    list(APPEND SSO_TARGETS mpi_reconstruct)

    # Build an OPM from the satellite's GNSS fix for ssm to propagate + upload.
    add_executable(gnss_opm utils/gnss_opm.c src/orbit/bestxyz.c src/orbit/shortarc.c src/proto/gnss_frag.c)
    target_include_directories(gnss_opm PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(gnss_opm PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(gnss_opm PRIVATE ${OPENSSL_LIBRARIES} m)
    target_link_packet_db(gnss_opm)
    target_link_sso_core(gnss_opm)
    list(APPEND SSO_TARGETS gnss_opm)

    # Report ADCS magnetometer readings, tying each to where the satellite
    # was via the closest TLE by epoch. Pure JSON parse + epoch math live in
    # adcs_mag.c (unit-tested); SGP4 propagation is gated on sgp4sdp4 the same
    # way rx_replay's is, so the tool still decodes readings on a host without
    # it (just no position).
    add_executable(mag_reports utils/mag_reports.c src/proto/adcs_mag.c src/proto/gnss_frag.c)
    target_include_directories(mag_reports PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(mag_reports PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(mag_reports PRIVATE ${OPENSSL_LIBRARIES} m)
    if (SGP4SDP4_LIB)
        target_compile_definitions(mag_reports PRIVATE WITH_SGP4SDP4)
        target_sources(mag_reports PRIVATE src/orbit/prediction.c src/orbit/oem.c)
        target_link_libraries(mag_reports PRIVATE ${SGP4SDP4_LIB})
    endif()
    target_link_packet_db(mag_reports)
    target_link_sso_core(mag_reports)
    list(APPEND SSO_TARGETS mag_reports)

    # Backfill the sent_tcmd table from historical tx.log files.
    add_executable(tcmd_import utils/tcmd_import.c src/proto/agenda_line.c)
    target_include_directories(tcmd_import PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(tcmd_import PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(tcmd_import PRIVATE ${OPENSSL_LIBRARIES} m)
    target_link_packet_db(tcmd_import)
    target_link_sso_core(tcmd_import)
    list(APPEND SSO_TARGETS tcmd_import)

    # Curses TUI sibling of packet_query. Links beacon_cts1 so it can
    # decode the extended (blob) beacon out of the stored bytes: the
    # rows recorded before the ground station knew that packet type are
    # in the database as "unknown" with no decoded text, and this tool
    # never writes to the database, so it decodes them as it loads them.
    if (NCURSES_FOUND)
        add_executable(packet_browser utils/packet_browser.c utils/cam_jpeg.c
                       src/beacon/beacon_cts1.c src/orbit/bestxyz.c
                       src/ui/ui_textfield.c)
        target_compile_definitions(packet_browser PRIVATE
            PACKET_BROWSER_HAVE_NCURSES)
        target_include_directories(packet_browser PRIVATE
            ${OPENSSL_INCLUDE_DIRS} ${NCURSES_INCLUDE_DIRS})
        target_link_directories(packet_browser PRIVATE
            ${OPENSSL_LIBRARY_DIRS} ${NCURSES_LIBRARY_DIRS})
        target_link_libraries(packet_browser PRIVATE
            ${OPENSSL_LIBRARIES} ${NCURSES_LIBRARIES} m)
        target_link_packet_db(packet_browser)
        target_link_sso_core(packet_browser)
        list(APPEND SSO_TARGETS packet_browser)

        # Command explorer over the sent_tcmd table (mirror of
        # packet_browser). Links beacon_cts1 for tcmd_response decoding.
        add_executable(tcmd_browser utils/tcmd_browser.c
                       src/beacon/beacon_cts1.c src/orbit/bestxyz.c
                       src/ui/ui_textfield.c)
        target_compile_definitions(tcmd_browser PRIVATE
            TCMD_BROWSER_HAVE_NCURSES)
        target_include_directories(tcmd_browser PRIVATE
            ${OPENSSL_INCLUDE_DIRS} ${NCURSES_INCLUDE_DIRS})
        target_link_directories(tcmd_browser PRIVATE
            ${OPENSSL_LIBRARY_DIRS} ${NCURSES_LIBRARY_DIRS})
        target_link_libraries(tcmd_browser PRIVATE
            ${OPENSSL_LIBRARIES} ${NCURSES_LIBRARIES} m)
        target_link_packet_db(tcmd_browser)
        target_link_sso_core(tcmd_browser)
        list(APPEND SSO_TARGETS tcmd_browser)

        # Day-at-a-time view of the SatNOGS archive: what the network
        # holds for the satellite against what we have pulled down, and
        # a way to mark passes and fetch them. Every request it makes
        # goes out through scripts/satnogs_pull.sh, so it links no HTTP
        # library of its own; it reads that script's day caches and the
        # packet DB, and spawns it to do anything else.
        add_executable(satnogs_browser utils/satnogs_browser.c
                       src/ui/ui_textfield.c)
        target_compile_definitions(satnogs_browser PRIVATE
            SATNOGS_BROWSER_HAVE_NCURSES)
        target_include_directories(satnogs_browser PRIVATE
            ${OPENSSL_INCLUDE_DIRS} ${NCURSES_INCLUDE_DIRS})
        target_link_directories(satnogs_browser PRIVATE
            ${OPENSSL_LIBRARY_DIRS} ${NCURSES_LIBRARY_DIRS})
        target_link_libraries(satnogs_browser PRIVATE
            ${OPENSSL_LIBRARIES} ${NCURSES_LIBRARIES} m)
        target_link_packet_db(satnogs_browser)
        target_link_sso_core(satnogs_browser)
        list(APPEND SSO_TARGETS satnogs_browser)
    endif()

    # Offline sliding-window decoder for WAV / raw S16_LE files.
    add_executable(rx_replay utils/rx_replay.c utils/wav_read.c
                   src/pipeline/decode_loop.c
                   src/dsp/asm_search.c src/dsp/modem.c src/dsp/modem_fsk.c
                   src/dsp/modem_iq.c src/dsp/modem_viterbi.c
                   src/dsp/sw_nco.c src/dsp/iq_burst.c src/dsp/frame_rssi.c
                   src/proto/ax100.c src/proto/rs.c src/proto/golay24.c
                   src/proto/csp.c src/proto/hmac_keyfile.c
                   src/beacon/beacon_cts1.c src/orbit/bestxyz.c src/pipeline/rx_tui.c
                   src/orbit/tle_csv.c)
    target_include_directories(rx_replay PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(rx_replay PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(rx_replay PRIVATE ${OPENSSL_LIBRARIES} m)
    if (SNDFILE_FOUND)
        target_compile_definitions(rx_replay PRIVATE HAVE_SNDFILE)
        target_include_directories(rx_replay PRIVATE ${SNDFILE_INCLUDE_DIRS})
        target_link_directories(rx_replay PRIVATE ${SNDFILE_LIBRARY_DIRS})
        target_link_libraries(rx_replay PRIVATE ${SNDFILE_LIBRARIES})
    endif()
    if (NCURSES_FOUND)
        target_compile_definitions(rx_replay PRIVATE RX_TUI_AVAILABLE)
        target_include_directories(rx_replay PRIVATE ${NCURSES_INCLUDE_DIRS})
        target_link_directories(rx_replay PRIVATE ${NCURSES_LIBRARY_DIRS})
        target_link_libraries(rx_replay PRIVATE ${NCURSES_LIBRARIES})
    endif()
    if (SGP4SDP4_LIB)
        target_compile_definitions(rx_replay PRIVATE WITH_SGP4SDP4)
        target_sources(rx_replay PRIVATE src/orbit/prediction.c src/orbit/oem.c)
        target_link_libraries(rx_replay PRIVATE ${SGP4SDP4_LIB})
    endif()
    target_link_packet_db(rx_replay)
    target_link_sso_core(rx_replay)
    list(APPEND SSO_TARGETS rx_replay)

    # AX100 framer self-test: structural audit + round trip across the
    # opts matrix + Golay/RS/HMAC error injection. Needs OpenSSL (HMAC)
    # so it lives in the OPENSSL_FOUND block.
    add_executable(ax100_selftest unit_tests/ax100_selftest.c
                   src/proto/ax100.c src/proto/rs.c
                   src/proto/golay24.c src/proto/hmac_keyfile.c)
    target_include_directories(ax100_selftest PRIVATE
        ${UNIT_TESTS_INCLUDE} ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(ax100_selftest PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(ax100_selftest PRIVATE ${OPENSSL_LIBRARIES} m)
    list(APPEND SSO_TARGETS ax100_selftest)

    # tx_burst selftest: pins the two simple_sat_ops TX policies the
    # operator depends on every pass — HMAC default-on (key passes
    # through to ax100 trailer; can be disabled by passing key=NULL)
    # and TX Doppler default-on (formula matches f_tx = carrier/(1-rr/c);
    # enable=0 short-circuits to nominal). Stubs out the UHD-touching
    # b210_rx_tx_core_burst symbol so we can link tx_burst.c without
    # libuhd.
    add_executable(tx_burst_selftest unit_tests/tx_burst_selftest.c
                   src/pipeline/tx_burst.c
                   src/proto/csp.c src/proto/ax100.c
                   src/proto/rs.c src/proto/golay24.c
                   src/proto/hmac_keyfile.c
                   src/dsp/asm_search.c src/dsp/modem.c src/dsp/fm_mod.c)
    target_include_directories(tx_burst_selftest PRIVATE
        ${UNIT_TESTS_INCLUDE} ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(tx_burst_selftest PRIVATE
        ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(tx_burst_selftest PRIVATE
        ${OPENSSL_LIBRARIES} m)
    list(APPEND SSO_TARGETS tx_burst_selftest)

    # CTS1 beacon WAV generator
    add_executable(beacon_gen utils/beacon_gen.c
                   src/proto/csp.c src/proto/golay24.c src/proto/ax100.c
                   src/proto/rs.c src/proto/hmac_keyfile.c src/dsp/asm_search.c src/dsp/modem.c)
    target_include_directories(beacon_gen PRIVATE ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(beacon_gen PRIVATE ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(beacon_gen PRIVATE ${OPENSSL_LIBRARIES} m)
    list(APPEND SSO_TARGETS beacon_gen)

    # SDR single-shot frame transmitter (B210 / libuhd)
    if (WITH_USRP_B210)
        add_executable(tx_frame_sdr utils/tx_frame_sdr.c
                       src/proto/csp.c src/proto/golay24.c src/proto/ax100.c
                       src/proto/rs.c src/proto/hmac_keyfile.c src/dsp/asm_search.c src/dsp/modem.c)
        target_include_directories(tx_frame_sdr PRIVATE
            ${OPENSSL_INCLUDE_DIRS} ${UHD_INCLUDE_DIRS})
        target_link_directories(tx_frame_sdr PRIVATE
            ${OPENSSL_LIBRARY_DIRS} ${UHD_LIBRARY_DIRS})
        target_link_libraries(tx_frame_sdr PRIVATE
            ${OPENSSL_LIBRARIES} ${UHD_LIBRARIES} m)
        target_link_sso_core(tx_frame_sdr)
        list(APPEND SSO_TARGETS tx_frame_sdr)

        # B210 record-only RX capture.
        add_executable(b210_rx_capture utils/b210_rx_capture.c
                       src/dsp/asm_search.c src/dsp/modem.c
                       src/dsp/sw_nco.c
                       src/hw/carrier_trim.c)
        target_include_directories(b210_rx_capture PRIVATE
            ${UHD_INCLUDE_DIRS})
        target_link_directories(b210_rx_capture PRIVATE
            ${UHD_LIBRARY_DIRS})
        target_link_libraries(b210_rx_capture PRIVATE
            ${UHD_LIBRARIES} m)
        target_link_sso_core(b210_rx_capture)
        list(APPEND SSO_TARGETS b210_rx_capture)

        # B210 RX-gain sweep: open at each gain step, dwell, measure
        # mean(I² + Q²). Uses the same b210_rx_tx_core wrapper that
        # simple_sat_ops' live receiver does, so the measurement
        # conditions (rate, decim, FIR cutoff) match operationally.
        add_executable(b210_gain_sweep utils/b210_gain_sweep.c
                       utils/pdf_writer.c
                       src/hw/b210_rx_tx_core.c
                       src/hw/sdr_backend.c src/hw/sdr_uhd.c
                       src/hw/sdr_usb_detect.c
                       src/hw/carrier_trim.c
                       src/dsp/fir_decim.c src/dsp/sw_nco.c
                       src/dsp/iq_burst.c
                       src/dsp/asm_search.c src/dsp/modem.c)
        # WITH_USRP_B210 must be defined for this target too: sdr_backend.c's
        # ops_for() only returns the UHD ops under this macro.
        target_compile_definitions(b210_gain_sweep PRIVATE WITH_USRP_B210)
        target_include_directories(b210_gain_sweep PRIVATE
            ${UHD_INCLUDE_DIRS})
        target_link_directories(b210_gain_sweep PRIVATE
            ${UHD_LIBRARY_DIRS})
        target_link_libraries(b210_gain_sweep PRIVATE
            ${UHD_LIBRARIES} m)
        if (LIBUSB_FOUND)
            target_compile_definitions(b210_gain_sweep PRIVATE HAVE_LIBUSB)
            target_include_directories(b210_gain_sweep PRIVATE ${LIBUSB_INCLUDE_DIRS})
            target_link_directories(b210_gain_sweep PRIVATE ${LIBUSB_LIBRARY_DIRS})
            target_link_libraries(b210_gain_sweep PRIVATE ${LIBUSB_LIBRARIES})
        endif()
        target_link_sso_core(b210_gain_sweep)
        list(APPEND SSO_TARGETS b210_gain_sweep)

        # Amateur-band voice courtesy tools. ham_listen pipes demodulated
        # NBFM to the speakers; ham_speak records the mic and transmits it
        # as one burst. Both drive the same b210_rx_tx_core chain as the
        # operational receiver, plus the vendored miniaudio for live audio
        # (mic/speaker) and (ham_speak) the shared FM modulator + upsampler.
        if (WITH_HAM_VOICE)
            # Common source set: the SDR chain (mirrors b210_gain_sweep) +
            # the self-contained miniaudio TU + the audio wrapper.
            set(HAM_COMMON_SRC
                src/audio/audio_io.c src/audio/miniaudio_impl.c
                src/hw/b210_rx_tx_core.c
                src/hw/sdr_backend.c src/hw/sdr_uhd.c
                src/hw/sdr_usb_detect.c src/hw/carrier_trim.c
                src/dsp/fir_decim.c src/dsp/sw_nco.c src/dsp/iq_burst.c
                src/dsp/asm_search.c src/dsp/modem.c)

            add_executable(ham_listen utils/ham_listen.c
                           src/audio/ogg_stream.c ${HAM_COMMON_SRC})
            add_executable(ham_speak  utils/ham_speak.c  ${HAM_COMMON_SRC}
                           src/dsp/fm_mod.c src/dsp/resample.c)

            foreach(ham_tgt ham_listen ham_speak)
                target_compile_definitions(${ham_tgt} PRIVATE WITH_USRP_B210)
                target_include_directories(${ham_tgt} PRIVATE
                    ${UHD_INCLUDE_DIRS}
                    ${CMAKE_CURRENT_SOURCE_DIR}/external/miniaudio
                    ${CMAKE_CURRENT_SOURCE_DIR}/src/audio)
                target_link_directories(${ham_tgt} PRIVATE ${UHD_LIBRARY_DIRS})
                target_link_libraries(${ham_tgt} PRIVATE ${UHD_LIBRARIES} m)
                if (LIBUSB_FOUND)
                    target_compile_definitions(${ham_tgt} PRIVATE HAVE_LIBUSB)
                    target_include_directories(${ham_tgt} PRIVATE ${LIBUSB_INCLUDE_DIRS})
                    target_link_directories(${ham_tgt} PRIVATE ${LIBUSB_LIBRARY_DIRS})
                    target_link_libraries(${ham_tgt} PRIVATE ${LIBUSB_LIBRARIES})
                endif()
                if (SSO_RTL_SDR_ENABLED)
                    # RX-only RTL-SDR support (ham_listen; ham_speak refuses
                    # TX on it at runtime). The backend source is required
                    # because sdr_backend.c's ops_for() references the RTL
                    # ops vtable under WITH_RTL_SDR.
                    target_compile_definitions(${ham_tgt} PRIVATE WITH_RTL_SDR)
                    target_sources(${ham_tgt} PRIVATE
                        ${CMAKE_CURRENT_SOURCE_DIR}/src/hw/sdr_rtlsdr.c)
                    target_include_directories(${ham_tgt} PRIVATE ${RTLSDR_INCLUDE_DIRS})
                    target_link_directories(${ham_tgt} PRIVATE ${RTLSDR_LIBRARY_DIRS})
                    target_link_libraries(${ham_tgt} PRIVATE ${RTLSDR_LIBRARIES})
                endif()
                # miniaudio backends: CoreAudio frameworks on macOS, the
                # dlopen'd ALSA/PulseAudio path needs libdl on Linux.
                if (APPLE)
                    target_link_libraries(${ham_tgt} PRIVATE
                        "-framework CoreFoundation" "-framework CoreAudio"
                        "-framework AudioToolbox")
                else()
                    target_link_libraries(${ham_tgt} PRIVATE ${CMAKE_DL_LIBS})
                endif()
                target_link_sso_core(${ham_tgt})
                list(APPEND SSO_TARGETS ${ham_tgt})
            endforeach()

            # ham_listen's --ogg-stdout streams the demodulated voice as
            # Ogg/Vorbis to stdout (for monitoring a remote ground station
            # over ssh). libsndfile does the encoding; it's already an
            # optional project dependency, so without it ham_listen still
            # builds and --ogg-stdout reports the missing support.
            if (SNDFILE_FOUND)
                target_compile_definitions(ham_listen PRIVATE HAVE_SNDFILE)
                target_include_directories(ham_listen PRIVATE ${SNDFILE_INCLUDE_DIRS})
                target_link_directories(ham_listen PRIVATE ${SNDFILE_LIBRARY_DIRS})
                target_link_libraries(ham_listen PRIVATE ${SNDFILE_LIBRARIES})
            endif()
        endif()

        # Live B210 RX + TX is no longer a separate target — the
        # daemon was folded into simple_sat_ops (FLYUFLS), which now
        # owns the device end-to-end. b210_rx_capture survives for
        # offline IQ recording; tx_frame_sdr survives for offline IQ
        # rendering. b210_rx_tx_core.c links into simple_sat_ops via
        # the WITH_USRP_B210 block below.
    endif()
else()
    message(STATUS "libcrypto not found; uplink_test and rx_decode will not be built.")
endif()

# When the satellite's SatNOGS observations either side of now start,
# coloured by whether stations received frames from them. Lists an hour
# at a time and, like satnogs_browser, reaches the network only through a
# script: scripts/satnogs_list_hour.sh. Needs nothing but ncurses.
if (NCURSES_FOUND)
    add_executable(satnogs_passes utils/satnogs_passes.c src/ipc/satnogs_cache.c)
    target_compile_definitions(satnogs_passes PRIVATE
        SATNOGS_PASSES_HAVE_NCURSES)
    target_include_directories(satnogs_passes PRIVATE ${NCURSES_INCLUDE_DIRS})
    target_link_directories(satnogs_passes PRIVATE ${NCURSES_LIBRARY_DIRS})
    target_link_libraries(satnogs_passes PRIVATE ${NCURSES_LIBRARIES})
    target_link_sso_core(satnogs_passes)
    list(APPEND SSO_TARGETS satnogs_passes)
endif()

# ----- SDR pre-flight probe (no OpenSSL / ncurses needed) --------------------
#
# `sdr_probe` reports which UHD device and antenna ports simple_sat_ops
# would use, plus any RTL-SDR dongles. Buildable on any host with an SDR
# library so the operator can confirm the hardware before a pass.
if (WITH_USRP_B210)
    add_executable(sdr_probe utils/sdr_probe.c src/hw/sdr_usb_detect.c)
    target_compile_definitions(sdr_probe PRIVATE WITH_USRP_B210)
    target_include_directories(sdr_probe PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/hw ${UHD_INCLUDE_DIRS})
    target_link_directories(sdr_probe PRIVATE ${UHD_LIBRARY_DIRS})
    target_link_libraries(sdr_probe PRIVATE ${UHD_LIBRARIES})
    if (LIBUSB_FOUND)
        target_compile_definitions(sdr_probe PRIVATE HAVE_LIBUSB)
        target_include_directories(sdr_probe PRIVATE ${LIBUSB_INCLUDE_DIRS})
        target_link_directories(sdr_probe PRIVATE ${LIBUSB_LIBRARY_DIRS})
        target_link_libraries(sdr_probe PRIVATE ${LIBUSB_LIBRARIES})
    endif()
    if (SSO_RTL_SDR_ENABLED)
        target_compile_definitions(sdr_probe PRIVATE WITH_RTL_SDR)
        target_include_directories(sdr_probe PRIVATE ${RTLSDR_INCLUDE_DIRS})
        target_link_directories(sdr_probe PRIVATE ${RTLSDR_LIBRARY_DIRS})
        target_link_libraries(sdr_probe PRIVATE ${RTLSDR_LIBRARIES})
    endif()
    list(APPEND SSO_TARGETS sdr_probe)
endif()

# ----- Optional: SGP4SDP4-dependent -----------------------------------------

if (SGP4SDP4_LIB)
    # Next-pass scheduling tool
    add_executable(next_in_queue apps/next_in_queue.c
                   src/orbit/prediction.c src/beacon/satellite_status.c
                   src/orbit/oem.c src/orbit/tle_csv.c)
    target_link_libraries(next_in_queue PRIVATE ${SGP4SDP4_LIB} m)
    list(APPEND SSO_TARGETS next_in_queue)

    # Print (and make, if missing) the folder for the next pass, for a shell
    # function to cd into. Shares the TLE pick and the folder rule with
    # simple_sat_ops through pass_lookup.c.
    add_executable(pass_folder apps/pass_folder.c src/control/pass_lookup.c
                   src/orbit/prediction.c src/orbit/oem.c src/ipc/sso_paths.c)
    target_link_libraries(pass_folder PRIVATE ${SGP4SDP4_LIB} m)
    list(APPEND SSO_TARGETS pass_folder)

    # Toy orbit-decay estimator
    add_executable(lifetime apps/lifetime.c
                   src/orbit/prediction.c src/orbit/oem.c src/orbit/tle_csv.c)
    target_link_libraries(lifetime PRIVATE ${SGP4SDP4_LIB} m)
    list(APPEND SSO_TARGETS lifetime)

    # Orbital-elements ("keps") summary table. Static element report only,
    # no propagation, so it needs neither ncurses nor prediction.c -- just
    # the library decode helpers plus sso_paths for the dated-TLE default.
    add_executable(tle_keps apps/tle_keps.c src/ipc/sso_paths.c)
    target_link_libraries(tle_keps PRIVATE ${SGP4SDP4_LIB} m)
    list(APPEND SSO_TARGETS tle_keps)

    # When FrontierSat crosses the cusp, the nightside auroral oval and the
    # subauroral (STEVE) zone: SGP4 positions turned into quasi-dipole
    # latitude and MLT by tracing IGRF-14 field lines (magcoords.c). The
    # default TLE comes from the packet database when sqlite3 is present.
    add_executable(region_crossings apps/region_crossings.c src/orbit/regions.c
                   src/orbit/magcoords.c src/orbit/prediction.c
                   src/orbit/oem.c src/orbit/tle_csv.c src/ipc/sso_paths.c)
    target_link_libraries(region_crossings PRIVATE ${SGP4SDP4_LIB} m)
    if (SQLITE3_FOUND)
        target_compile_definitions(region_crossings PRIVATE WITH_SQLITE3)
        target_include_directories(region_crossings PRIVATE ${SQLITE3_INCLUDE_DIRS})
        target_link_directories(region_crossings PRIVATE ${SQLITE3_LIBRARY_DIRS})
        target_link_libraries(region_crossings PRIVATE ${SQLITE3_LIBRARIES})
    endif()
    list(APPEND SSO_TARGETS region_crossings)

    # The mission planner: plans of activities expanded into agendas in the
    # team's layout and checked before export, the orbit (passes, sunlight,
    # region crossings) and the spacecraft's recent status beside them.
    # Curses with wide characters for its box and block glyphs.
    if (NCURSESW_FOUND)
        add_executable(mission_planner utils/mission_planner.c
                       utils/mission_planner_data.c utils/mission_planner_tui.c
                       ${PLAN_CORE_SOURCES} ${PLAN_CHECK_SOURCES} src/plan/plan_status.c
                       src/plan/plan_summary.c src/third_party/stb/stb_impl.c
                       src/orbit/regions.c src/orbit/magcoords.c src/orbit/prediction.c
                       src/orbit/oem.c src/orbit/tle_csv.c src/orbit/bestxyz.c
                       src/ipc/sso_paths.c src/ipc/satnogs_cache.c
                       src/beacon/beacon_cts1.c src/beacon/beacon_series.c
                       src/ui/ui_textfield.c)
        target_include_directories(mission_planner PRIVATE ${NCURSESW_INCLUDE_DIRS}
                                   src/third_party/stb)
        target_compile_options(mission_planner PRIVATE ${NCURSESW_CFLAGS_OTHER})
        target_link_directories(mission_planner PRIVATE ${NCURSESW_LIBRARY_DIRS})
        target_link_libraries(mission_planner PRIVATE ${NCURSESW_LIBRARIES}
                              ${SGP4SDP4_LIB} Threads::Threads m)
        if (SQLITE3_FOUND)
            target_compile_definitions(mission_planner PRIVATE WITH_SQLITE3)
            target_include_directories(mission_planner PRIVATE ${SQLITE3_INCLUDE_DIRS})
            target_link_directories(mission_planner PRIVATE ${SQLITE3_LIBRARY_DIRS})
            target_link_libraries(mission_planner PRIVATE ${SQLITE3_LIBRARIES})
        endif()
        list(APPEND SSO_TARGETS mission_planner)
    endif()

    # The region and shadow search (src/orbit/regions.c) against the
    # crossings region_crossings printed before the search moved out of it,
    # similar-triangle shadow radii, and the closed-form cylindrical eclipse.
    add_executable(regions_selftest unit_tests/regions_selftest.c src/orbit/regions.c
                   src/orbit/magcoords.c src/orbit/prediction.c
                   src/orbit/oem.c src/orbit/tle_csv.c src/ipc/sso_paths.c)
    target_include_directories(regions_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
    target_compile_definitions(regions_selftest PRIVATE
        FIXTURE_DIR="${CMAKE_SOURCE_DIR}/unit_tests/fixtures")
    target_link_libraries(regions_selftest PRIVATE ${SGP4SDP4_LIB} m)
    list(APPEND SSO_TARGETS regions_selftest)

    # IGRF-14 field, quasi-dipole coordinates and MLT against IRI's IGRF,
    # apexpy and a dipole-only closed form. Pure math; no SGP4.
    add_executable(magcoords_selftest
                   unit_tests/magcoords_selftest.c src/orbit/magcoords.c)
    target_include_directories(magcoords_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
    target_link_libraries(magcoords_selftest PRIVATE m)
    list(APPEND SSO_TARGETS magcoords_selftest)

    # TLE from a single GNSS position/velocity state vector. ECEF->inertial,
    # a two-body solve for a guess, then an SGP4 differential correction so
    # the elements reproduce the state under this build's own propagator.
    # Drives SGP4 directly (no select_ephemeris), so just the library + m.
    add_executable(tle_from_state apps/tle_from_state.c src/orbit/bestxyz.c)
    target_link_libraries(tle_from_state PRIVATE ${SGP4SDP4_LIB} m)
    list(APPEND SSO_TARGETS tle_from_state)

    # Closest-approach (conjunction) finder for two satellites. Pure SGP4 +
    # the conjunction.c geometry/Pc math; no ncurses, no UHD, so it builds
    # wherever next_in_queue does.
    add_executable(conjunction apps/conjunction.c
                   src/orbit/conjunction.c src/orbit/prediction.c
                   src/orbit/oem.c src/ui/duration_fmt.c)
    target_link_libraries(conjunction PRIVATE ${SGP4SDP4_LIB} m)
    list(APPEND SSO_TARGETS conjunction)

    # Conjunction geometry + Foster (1992) Pc self-test. Pure math, links only
    # the module under test; no SGP4/ncurses.
    add_executable(conjunction_selftest
                   unit_tests/conjunction_selftest.c src/orbit/conjunction.c)
    target_include_directories(conjunction_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
    target_link_libraries(conjunction_selftest PRIVATE m)
    list(APPEND SSO_TARGETS conjunction_selftest)

    # Live side-by-side TLE comparison (needs ncurses for the live UI).
    if (NCURSES_FOUND)
        add_executable(tle_compare apps/tle_compare.c
                       src/orbit/prediction.c src/orbit/oem.c src/orbit/tle_csv.c)
        target_include_directories(tle_compare PRIVATE ${NCURSES_INCLUDE_DIRS})
        target_link_directories(tle_compare PRIVATE ${NCURSES_LIBRARY_DIRS})
        target_link_libraries(tle_compare PRIVATE
                              ${SGP4SDP4_LIB} ${NCURSES_LIBRARIES} m)
        list(APPEND SSO_TARGETS tle_compare)
    endif()

    # Prediction self-test: load a frozen fixture TLE, exercise
    # tle_default_path / load_tle / update_satellite_position /
    # update_pass_predictions, and assert physically-plausible ranges.
    # Pulls oem.c + ncurses through prediction.c's transitive deps.
    add_executable(prediction_selftest
                   unit_tests/prediction_selftest.c
                   src/orbit/prediction.c src/orbit/oem.c)
    target_include_directories(prediction_selftest PRIVATE ${UNIT_TESTS_INCLUDE})
    target_link_libraries(prediction_selftest PRIVATE ${SGP4SDP4_LIB} m)
    if (NCURSES_FOUND)
        target_include_directories(prediction_selftest PRIVATE
            ${NCURSES_INCLUDE_DIRS})
        target_link_directories(prediction_selftest PRIVATE
            ${NCURSES_LIBRARY_DIRS})
        target_link_libraries(prediction_selftest PRIVATE
            ${NCURSES_LIBRARIES})
    endif()
    list(APPEND SSO_TARGETS prediction_selftest)
else()
    message(STATUS "libsgp4sdp4 not found; next_in_queue, lifetime, simple_sat_ops will not be built.")
endif()

# ----- Full operator UI (needs ncurses + SGP4 + OpenSSL) --------------------
# simple_sat_ops now owns the live RF chain too: B210 RX + AX100 decode +
# in-process TX bursts. The framing / decode / squelch / HMAC sources are
# linked directly; the UHD-dependent pieces sit behind WITH_USRP_B210.

if (NCURSES_FOUND AND SGP4SDP4_LIB AND OPENSSL_FOUND)
    add_executable(simple_sat_ops apps/main.c apps/cli_args.c
                   src/ui/tui.c src/ui/spectrogram.c src/ui/panels.c
                   src/ui/duration_fmt.c src/ui/ui_text.c
                   src/ui/tx_compose.c src/ui/tx_log.c src/ui/viewer.c
                   src/ui/auto_tcmd.c src/ui/cmd_line.c src/ui/input.c
                   src/ui/keybindings.c
                   src/ui/ui_textfield.c
                   src/ui/live_waterfall.c
                   src/control/pass_session.c src/control/pass_lookup.c
                   src/control/scan_sky.c
                   src/control/tracking.c src/control/operator_ipc.c
                   src/control/operator_audio.c
                   src/audio/ogg_stream.c
                   src/control/hw_bringup.c
                   src/orbit/prediction.c src/orbit/oem.c
                   src/orbit/pursuit.c
                   src/hw/antenna_rotator.c
                   src/hw/antenna_rotator_async.c
                   src/hw/rotator_calibrate.c
                   src/hw/tr_switch.c src/hw/tr_switch_find.c
                   src/beacon/telemetry.c
                   src/pipeline/decode_loop.c
                   src/dsp/asm_search.c src/dsp/modem.c src/dsp/modem_fsk.c
                   src/dsp/modem_iq.c src/dsp/modem_viterbi.c
                   src/proto/ax100.c src/proto/rs.c
                   src/proto/golay24.c src/proto/csp.c
                   src/proto/hmac_keyfile.c
                   src/proto/agenda_line.c
                   src/proto/tcmd_lint.c src/proto/tcmd_spec.c
                   src/proto/sso_pseudo.c
                   src/beacon/beacon_cts1.c src/orbit/bestxyz.c
                   src/orbit/tle_csv.c
                   src/dsp/biquad.c src/dsp/monitor_squelch.c)
    target_include_directories(simple_sat_ops PRIVATE
        ${NCURSES_INCLUDE_DIRS} ${OPENSSL_INCLUDE_DIRS})
    target_link_directories(simple_sat_ops PRIVATE
        ${NCURSES_LIBRARY_DIRS} ${OPENSSL_LIBRARY_DIRS})
    target_link_libraries(simple_sat_ops PRIVATE
        ${SGP4SDP4_LIB} ${NCURSES_LIBRARIES} ${OPENSSL_LIBRARIES} m pthread)
    # Live-audio relay to viewers (operator_audio.c + ogg_stream.c). The
    # Ogg/Vorbis encode needs libsndfile; without it ogg_stream stubs out and
    # the operator answers viewer audio requests "unavailable" (telemetry
    # is unaffected).
    if (SNDFILE_FOUND)
        target_compile_definitions(simple_sat_ops PRIVATE HAVE_SNDFILE)
        target_include_directories(simple_sat_ops PRIVATE ${SNDFILE_INCLUDE_DIRS})
        target_link_directories(simple_sat_ops PRIVATE ${SNDFILE_LIBRARY_DIRS})
        target_link_libraries(simple_sat_ops PRIVATE ${SNDFILE_LIBRARIES})
    endif()
    # Shared SDR RX/TX chain + the dispatcher, compiled whenever at least
    # one backend is enabled. SSO_WITH_SDR gates the SDR-general code in
    # apps/main.c (which is now device-agnostic). Per-device backends
    # (sdr_uhd.c / sdr_rtlsdr.c) are added under their own option below.
    if (WITH_USRP_B210 OR SSO_RTL_SDR_ENABLED)
        target_compile_definitions(simple_sat_ops PRIVATE SSO_WITH_SDR)
        target_sources(simple_sat_ops PRIVATE
                       src/hw/b210_rx_tx_core.c
                       src/hw/sdr_backend.c
                       src/hw/carrier_trim.c
                       src/dsp/fir_decim.c src/dsp/sw_nco.c
                       src/dsp/iq_burst.c src/dsp/fm_mod.c
                       src/pipeline/rx_session.c src/pipeline/tx_burst.c)
    endif()
    if (WITH_USRP_B210)
        target_compile_definitions(simple_sat_ops PRIVATE WITH_USRP_B210)
        target_sources(simple_sat_ops PRIVATE src/hw/sdr_uhd.c src/hw/sdr_usb_detect.c)
        target_include_directories(simple_sat_ops PRIVATE ${UHD_INCLUDE_DIRS})
        target_link_directories(simple_sat_ops PRIVATE ${UHD_LIBRARY_DIRS})
        target_link_libraries(simple_sat_ops PRIVATE ${UHD_LIBRARIES})
        if (LIBUSB_FOUND)
            target_compile_definitions(simple_sat_ops PRIVATE HAVE_LIBUSB)
            target_include_directories(simple_sat_ops PRIVATE ${LIBUSB_INCLUDE_DIRS})
            target_link_directories(simple_sat_ops PRIVATE ${LIBUSB_LIBRARY_DIRS})
            target_link_libraries(simple_sat_ops PRIVATE ${LIBUSB_LIBRARIES})
        endif()
    endif()
    if (SSO_RTL_SDR_ENABLED)
        target_compile_definitions(simple_sat_ops PRIVATE WITH_RTL_SDR)
        target_sources(simple_sat_ops PRIVATE src/hw/sdr_rtlsdr.c)
        target_include_directories(simple_sat_ops PRIVATE ${RTLSDR_INCLUDE_DIRS})
        target_link_directories(simple_sat_ops PRIVATE ${RTLSDR_LIBRARY_DIRS})
        target_link_libraries(simple_sat_ops PRIVATE ${RTLSDR_LIBRARIES})
    endif()
    target_link_packet_db(simple_sat_ops)
    target_link_sso_core(simple_sat_ops)
    list(APPEND SSO_TARGETS simple_sat_ops)
else()
    message(STATUS "simple_sat_ops requires ncurses + sgp4sdp4 + libcrypto; skipping.")
endif()

# ----- Install --------------------------------------------------------------
#
# Ground-machine deployment goes to ${CMAKE_INSTALL_PREFIX}/bin (default
# /usr/local/bin, system-wide). The operator-mode tools need to be on PATH
# for every account in sso-ops, and /usr/local/bin is the canonical location.
# `make install` requires sudo on most setups. Paths come from GNUInstallDirs
# so a custom prefix / DESTDIR staging works.

install(TARGETS ${SSO_TARGETS} DESTINATION ${CMAKE_INSTALL_BINDIR})

# simple_sat_ops and the other uplink tools read the HMAC keyfile to sign
# (and, with --hmac, verify) AX100 frames. Operators must be able to run
# them without being able to read the key bytes themselves. The mechanism:
# install each keyfile-reading binary setgid to SSO_RUNNER_GROUP — the
# group allowed to read the key (the key file is
# root:${SSO_RUNNER_GROUP} 0640) — while operators are NOT members of that
# group. The binary's effective group lets it read the key; a setgid
# process is also non-dumpable, so the key can't be scraped out of its
# memory. See the HMAC keyfile notes in the manual.
#
# This has to live in `install` rather than as a one-off chmod on the
# ground machine, because every `sudo make install` copies a fresh binary
# back to plain 0755 and would silently drop the setgid bit.
#
# SSO_HMAC_TARGETS is exactly the set of binaries that #include
# hmac_keyfile.h — keep it in sync with that set. (Display-only tools that
# merely show the hmac_ok DB column, e.g. packet_browser, are not here:
# they never read the key.)
#
# Self-gating: if the group doesn't exist (dev hosts, or a new ground
# machine before its one-time `groupadd ${SSO_RUNNER_GROUP}`), chgrp fails
# and the binary is left at the default 0755 with a clear notice — never
# an install error. Set SSO_RUNNER_GROUP empty to opt out entirely.
set(SSO_RUNNER_GROUP "sso-runner" CACHE STRING
    "Group allowed to read the HMAC keyfile; the uplink tools install setgid to it so operators can TX/verify without reading the key. Empty = plain install.")
set(SSO_HMAC_TARGETS simple_sat_ops uplink_test rx_decode rx_replay tx_frame_sdr)

if (SSO_RUNNER_GROUP)
    foreach(_sso_t IN LISTS SSO_HMAC_TARGETS)
        if (TARGET ${_sso_t})
            install(CODE "
                set(_sso_bin \"\$ENV{DESTDIR}${CMAKE_INSTALL_FULL_BINDIR}/${_sso_t}\")
                execute_process(
                    COMMAND chgrp \"${SSO_RUNNER_GROUP}\" \"\${_sso_bin}\"
                    RESULT_VARIABLE _sso_chgrp_rc
                    ERROR_QUIET)
                if (_sso_chgrp_rc STREQUAL \"0\")
                    # chgrp clears the setgid bit (the kernel does this even
                    # for root on modern Linux), so set the mode AFTER it.
                    execute_process(COMMAND chmod 2755 \"\${_sso_bin}\")
                    message(STATUS
                        \"${_sso_t}: installed setgid ${SSO_RUNNER_GROUP} — HMAC key readable by the program, not by operators\")
                else()
                    message(STATUS
                        \"${_sso_t}: group '${SSO_RUNNER_GROUP}' not present; left at 0755 — HMAC setgid protection NOT applied (run 'sudo groupadd --system ${SSO_RUNNER_GROUP}' on the ground machine, then re-install)\")
                endif()
            ")
        endif()
    endforeach()
endif()

# Operator-facing helper scripts only, listed explicitly. A GLOB over
# scripts/*.{sh,py} would also ship the dev/codegen/test scripts
# (gen_tcmd_spec.py, lint_warnings.sh, self_test_smoke.sh, decode_regression.sh)
# and the one-time root setup (sso_setup_root.sh) as operator binaries on
# PATH. Add a new operator script here when you write one.
set(SSO_OPERATOR_SCRIPTS
    scripts/antenna_cam.sh
    scripts/clean_tx_logs.sh
    scripts/decode_passes.sh
    scripts/fetch_tle.sh
    scripts/gate_beacon_audio.sh
    scripts/migrate_gnss_label.sh
    scripts/next_satellite.sh
    scripts/nextpass.sh
    scripts/noise_skymap.py
    scripts/pcm2wav.sh
    scripts/plot_sky_pass.py
    scripts/plot_sky_pass.sh
    scripts/rx_record.sh
    scripts/satnogs_list_hour.sh
    scripts/satnogs_pull.sh
    scripts/scan_iq.py
    scripts/sso_admin.sh
    scripts/stream_latest_iq.sh
    scripts/upcoming_amateur_satellite_passes.sh
    scripts/verify_uplink_frame.py)
list(TRANSFORM SSO_OPERATOR_SCRIPTS PREPEND "${CMAKE_SOURCE_DIR}/")
install(PROGRAMS ${SSO_OPERATOR_SCRIPTS} DESTINATION ${CMAKE_INSTALL_BINDIR})

# Sysadmin examples — copied to /usr/local/share/sso/etc/ alongside the
# binaries. Sysadmin then installs them into /etc/ during the one-time
# ground-machine setup. See scripts/sso_setup_root.sh.
install(DIRECTORY etc/ DESTINATION ${CMAKE_INSTALL_DATADIR}/sso/etc
        FILES_MATCHING
            PATTERN "*.conf"
            PATTERN "*.rules"
            PATTERN "sso")

# ----- ctest registration ---------------------------------------------------
#
# Until now the only way to run the suite was the interactive ncurses
# unit_test_runner, which needs a terminal and a human at the keyboard.
# That kept the tests out of any automated check. Register every
# *_selftest target that actually got built (the set varies with which
# optional libraries the host has) so `ctest` runs them unattended and
# fails on the first non-zero exit:
#
#     cmake --build build --target selftests   # build them all
#     ctest --test-dir build --output-on-failure
#
# This iterates SSO_TARGETS, so a newly added selftest is picked up with
# no edit here. The `selftests` aggregate target lets CI build the whole
# set without naming each one (and so without rotting when tests are
# added). unit_test_runner is excluded by the _selftest$ name match.
enable_testing()
set(SSO_SELFTEST_TARGETS "")
foreach(_sso_t IN LISTS SSO_TARGETS)
    if (_sso_t MATCHES "_selftest$")
        add_test(NAME ${_sso_t} COMMAND ${_sso_t})
        set_tests_properties(${_sso_t} PROPERTIES TIMEOUT 120)
        list(APPEND SSO_SELFTEST_TARGETS ${_sso_t})
    endif()
endforeach()
if (SSO_SELFTEST_TARGETS)
    add_custom_target(selftests DEPENDS ${SSO_SELFTEST_TARGETS})
endif()
