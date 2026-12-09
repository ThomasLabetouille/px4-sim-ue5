# Error-state EKF of drone-nav-estimation, run on SimCore sensors (see NavEst/README.md).
add_library(navest STATIC src/eskf.cpp src/nav_runner.cpp)
target_include_directories(navest PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(navest PUBLIC simcore Eigen3::Eigen PRIVATE px4sim_options)
set_target_properties(navest PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(PX4SIM_BUILD_TESTS)
  # The original R3 filter, unmodified but for its namespace, as the reference for the equivalence test.
  add_executable(navest_tests tests/main.cpp tests/test_navest.cpp tests/reference/eskf_r3.cpp)
  target_include_directories(navest_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
  target_link_libraries(navest_tests PRIVATE navest px4sim_options)
  target_compile_definitions(navest_tests PRIVATE PX4SIM_CONFIG_DIR="${PROJECT_SOURCE_DIR}/Config")
  add_test(NAME navest_tests COMMAND navest_tests)

  # Own executable: it replaces the global operator new to count allocations.
  add_executable(navest_alloc_test tests/test_navest_alloc.cpp)
  target_link_libraries(navest_alloc_test PRIVATE navest px4sim_options)
  target_compile_definitions(navest_alloc_test PRIVATE PX4SIM_CONFIG_DIR="${PROJECT_SOURCE_DIR}/Config")
  add_test(NAME navest_alloc_test COMMAND navest_alloc_test)
endif()
