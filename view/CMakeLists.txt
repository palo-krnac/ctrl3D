add_library(ctrl3d_view STATIC
  src/Raster.cpp
)
add_library(ctrl3d::view ALIAS ctrl3d_view)

target_include_directories(ctrl3d_view PUBLIC include)
target_link_libraries(ctrl3d_view PUBLIC ctrl3d::geom)
