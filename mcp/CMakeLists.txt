add_library(ctrl3d_mcp STATIC
  src/Server.cpp
)
add_library(ctrl3d::mcp ALIAS ctrl3d_mcp)

target_include_directories(ctrl3d_mcp PUBLIC include)
target_link_libraries(ctrl3d_mcp
  PUBLIC ctrl3d::core ctrl3d::geom ctrl3d::io ctrl3d::view
  PRIVATE nlohmann_json::nlohmann_json)

# The robot library in the source tree, for a build that is not installed.
target_compile_definitions(ctrl3d_mcp PRIVATE CTRL3D_ROBOT_LIBRARY="${CMAKE_SOURCE_DIR}/app/resources/robots")
# One source file with every tool: more sections than an MSVC object holds by default.
if(MSVC)
  target_compile_options(ctrl3d_mcp PRIVATE /bigobj)
endif()
