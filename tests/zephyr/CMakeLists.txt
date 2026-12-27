cmake_minimum_required(VERSION 3.20.0)
list(APPEND EXTRA_ZEPHYR_MODULES "${CMAKE_CURRENT_SOURCE_DIR}/../..")
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(powerfeather_sim7080g)

set(mock ${ZEPHYR_BASE}/tests/subsys/modem/mock)
target_sources(app PRIVATE main.cpp ${mock}/modem_backend_mock.c)
target_include_directories(app PRIVATE ${mock} ${ZEPHYR_BASE}/subsys/modem)
target_link_options(app PUBLIC "LINKER:--wrap=pm_device_runtime_put"
                               "LINKER:--wrap=modem_pipe_transmit_chain")
