# SPDX-License-Identifier: LicenseRef-CSSL-1.0

add_executable(test_ldpc_unpack_output_cuda32 test_ldpc_unpack_output_cuda32.cpp ../ldpc_unpack_output_cuda32.c)
target_link_libraries(test_ldpc_unpack_output_cuda32 PRIVATE GTest::gtest)
add_dependencies(tests test_ldpc_unpack_output_cuda32)
add_test(NAME test_ldpc_unpack_output_cuda32
  COMMAND ./test_ldpc_unpack_output_cuda32)

if (ENABLE_LDPC_CUDA)
  add_executable(test_ldpc_rate_matching_cuda
    test_ldpc_rate_matching_cuda.cpp
    ../ldpc_rate_matching.cu
    ../../nrLDPC_coding_segment/nr_rate_matching.c)
  target_link_libraries(test_ldpc_rate_matching_cuda PRIVATE GTest::gtest minimal_lib)
  if (LDPC_GPU_BACKEND STREQUAL "HIP")
    enable_language(HIP)
    set_source_files_properties(../ldpc_rate_matching.cu PROPERTIES LANGUAGE HIP)
    target_link_libraries(test_ldpc_rate_matching_cuda PRIVATE hip::device)
  else()
    enable_language(CUDA)
    target_include_directories(test_ldpc_rate_matching_cuda PRIVATE ${CMAKE_CUDA_TOOLKIT_INCLUDE_DIRECTORIES})
  endif()
  add_dependencies(tests test_ldpc_rate_matching_cuda)
  add_test(NAME test_ldpc_rate_matching_cuda
    COMMAND ./test_ldpc_rate_matching_cuda)
endif()
