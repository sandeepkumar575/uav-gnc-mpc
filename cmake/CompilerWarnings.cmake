# Strict, practical compiler warnings for project targets.
add_library(uav_project_warnings INTERFACE)

if(MSVC)
  target_compile_options(uav_project_warnings INTERFACE /W4 /permissive-)
else()
  target_compile_options(uav_project_warnings INTERFACE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
  )
endif()
