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

add_executable(test_smoke
  test_smoke.cpp
)

target_link_libraries(test_smoke
  PRIVATE
    uav_gnc::common
    GTest::gtest_main
    uav_project_warnings
)

gtest_discover_tests(test_smoke)
