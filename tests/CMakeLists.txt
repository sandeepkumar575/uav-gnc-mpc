find_package(GTest QUIET)
if(NOT GTest_FOUND)
  message(STATUS "GoogleTest not found locally; fetching v1.14.0 via FetchContent")
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  FetchContent_MakeAvailable(googletest)
endif()

include(GoogleTest)

function(add_uav_test target_name source_file)
  add_executable(${target_name} ${source_file})
  target_link_libraries(${target_name}
    PRIVATE
      uav_gnc::simulation
      GTest::gtest_main
      uav_project_warnings
  )
  gtest_discover_tests(${target_name})
endfunction()

add_uav_test(test_smoke test_smoke.cpp)
add_uav_test(test_quaternion test_quaternion.cpp)
add_uav_test(test_rk4 test_rk4.cpp)
add_uav_test(test_quadrotor_dynamics test_quadrotor_dynamics.cpp)
add_uav_test(test_simulator test_simulator.cpp)
