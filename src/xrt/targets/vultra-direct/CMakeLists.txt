# SPDX-License-Identifier: BSL-1.0
add_library(vultra-direct SHARED direct.c)
target_link_libraries(vultra-direct PRIVATE aux_util aux_vk comp_main comp_multi ipc_server base target_instance target_lists)
target_link_options(vultra-direct PRIVATE "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/exports.map" "LINKER:-z,defs")
install(TARGETS vultra-direct LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT VultraDirect)
install(FILES ../../include/xrt/vultra_direct.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/xrt COMPONENT VultraDirect)
