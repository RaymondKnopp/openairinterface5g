# SPDX-License-Identifier: LicenseRef-CSSL-1.0

add_executable(test_ue_low_phy test_ue_low_phy.cpp test_ref.c)
target_link_libraries(test_ue_low_phy PRIVATE
  -Wl,--start-group ue_low_phy PHY_NR_UE PHY_NR_COMMON nr_phy_common nr_common crc_byte ds UTIL CONFIG_LIB -Wl,--end-group m GTest::gtest)
add_dependencies(tests test_ue_low_phy)
add_test(NAME test_ue_low_phy COMMAND ./test_ue_low_phy)
set_tests_properties(test_ue_low_phy PROPERTIES
  ENVIRONMENT "LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/lsan.supp")

add_executable(test_ue_low_phy_remote test_ue_low_phy_remote.cpp test_ref.c)
target_link_libraries(test_ue_low_phy_remote PRIVATE
  -Wl,--start-group ue_low_phy_remote ue_low_phy PHY_NR_UE PHY_NR_COMMON nr_phy_common nr_common crc_byte ds UTIL CONFIG_LIB -Wl,--end-group m GTest::gtest)
add_dependencies(tests test_ue_low_phy_remote)
add_test(NAME test_ue_low_phy_remote COMMAND ./test_ue_low_phy_remote)
set_tests_properties(test_ue_low_phy_remote PROPERTIES
  ENVIRONMENT "LSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/lsan.supp")
