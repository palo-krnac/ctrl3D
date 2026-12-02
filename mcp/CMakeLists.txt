find_package(nlohmann_json 3.11 CONFIG QUIET)
if(NOT nlohmann_json_FOUND)
  include(FetchContent)
  FetchContent_Declare(nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
    GIT_SHALLOW TRUE)
  set(JSON_BuildTests OFF CACHE INTERNAL "")
  FetchContent_MakeAvailable(nlohmann_json)
endif()

add_library(ctrl3d_mcp STATIC
  src/Server.cpp
)
add_library(ctrl3d::mcp ALIAS ctrl3d_mcp)

target_include_directories(ctrl3d_mcp PUBLIC include)
target_link_libraries(ctrl3d_mcp
  PUBLIC ctrl3d::core ctrl3d::geom
  PRIVATE nlohmann_json::nlohmann_json)
