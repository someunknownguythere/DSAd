cmake_minimum_required(VERSION 3.16)

# Trỏ về thư mục components/ chung ở gốc dự án để tái sử dụng thư viện ds_proto
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../../components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dsad_terminal_tx)
