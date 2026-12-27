# SPDX-License-Identifier: LicenseRef-CSSL-1.0

# UE Low-PHY: timebase, client port, device.
add_library(ue_low_phy STATIC wait.c timebase.c port.c device.c)
target_link_libraries(ue_low_phy PUBLIC radio_common)

# UE anchor service: cell search on the device's RX ring.
add_library(ue_low_phy_sync STATIC sync.c ssb_search.c)
target_link_libraries(ue_low_phy_sync PUBLIC ue_low_phy)

# UE Low-PHY on another machine: the UE host's side and the server.
add_library(ue_low_phy_remote STATIC external.c link.c link_udp.c remote.c serve.c
  ${OPENAIR_DIR}/fronthaul/common/fh_compression.cpp) # its target needs OAI_RU_FRONTHAUL and DPDK
target_link_libraries(ue_low_phy_remote PUBLIC ue_low_phy)
add_boolean_option(ENABLE_UE_LOW_PHY_DPDK OFF "DPDK link between the UE and its Low-PHY on another machine" OFF)
if(ENABLE_UE_LOW_PHY_DPDK)
  find_package(PkgConfig REQUIRED)
  # use env var PKG_CONFIG_PATH to override paths to libdpdk.pc
  pkg_check_modules(ue_low_phy_dpdk REQUIRED IMPORTED_TARGET libdpdk>=20.11)
  # as in fronthaul/: DPDK's -march would override the one of CMAKE_C_FLAGS
  get_target_property(_dpdk_cflags PkgConfig::ue_low_phy_dpdk INTERFACE_COMPILE_OPTIONS)
  if(_dpdk_cflags)
    list(FILTER _dpdk_cflags EXCLUDE REGEX "^-march=")
    set_target_properties(PkgConfig::ue_low_phy_dpdk PROPERTIES INTERFACE_COMPILE_OPTIONS "${_dpdk_cflags}")
  endif()
  target_sources(ue_low_phy_remote PRIVATE link_dpdk.c)
  target_compile_definitions(ue_low_phy_remote PRIVATE UE_LOW_PHY_DPDK)
  target_link_libraries(ue_low_phy_remote PRIVATE PkgConfig::ue_low_phy_dpdk)
endif()

if(ENABLE_TESTS)
  add_subdirectory(tests)
endif()
