cmake_minimum_required(VERSION 3.16)

set(ENV{IDF_COMPONENT_MANAGER} "0")
set(PROJECT_VER "0.1.0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(elrs_sdr_tx_c5)
