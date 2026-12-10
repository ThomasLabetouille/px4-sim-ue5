# Interoperability outputs computed from the simulator truth: DIS Entity State PDU (SRS section 9).
# No network code here: PX4Link sends the octets.
add_library(interop STATIC src/dis.cpp)
target_include_directories(interop PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(interop PUBLIC simcore PRIVATE px4sim_options)

if(PX4SIM_BUILD_TESTS)
  add_executable(interop_tests tests/test_dis.cpp)
  target_link_libraries(interop_tests PRIVATE interop px4sim_options)
  add_test(NAME interop_tests COMMAND interop_tests)
endif()
