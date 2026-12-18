add_library(ctrl3d_view STATIC
  src/Raster.cpp
  src/PathTracer.cpp
  src/Video.cpp
  src/SimCamera.cpp
)
add_library(ctrl3d::view ALIAS ctrl3d_view)

target_include_directories(ctrl3d_view PUBLIC include)
find_package(Threads REQUIRED)
target_link_libraries(ctrl3d_view PUBLIC ctrl3d::geom PRIVATE Threads::Threads)
