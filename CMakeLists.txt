cmake_minimum_required(VERSION 3.24)

project(ctrl3D VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# AUTO = build the part when its dependency is found, ON = require it, OFF = skip it.
set(CTRL3D_WITH_OCCT "AUTO" CACHE STRING "Use Open CASCADE as the geometry kernel (AUTO, ON, OFF)")
set(CTRL3D_BUILD_APP "AUTO" CACHE STRING "Build the Qt 6 desktop application (AUTO, ON, OFF)")
option(CTRL3D_BUILD_TESTS "Build the unit tests" ON)

if(MSVC)
  add_compile_options(/W4 /utf-8)
else()
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# JSON for the MCP server and its tests. Found here, at the top level, so the
# imported target is visible in every subdirectory.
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


# OPC UA for virtual commissioning (open62541 with mbedTLS); off: no OPC UA server.
option(CTRL3D_OPCUA "OPC UA server for virtual commissioning (open62541, mbedTLS)" ON)
if(CTRL3D_OPCUA)
  enable_language(C)
  add_subdirectory(third_party/open62541)
endif()

# Layers, bottom up. A layer may only use the layers listed before it.
add_subdirectory(core)   # document, feature tree; no Qt, no OCCT
add_subdirectory(geom)   # the only place that talks to the geometry kernel
add_subdirectory(io)     # reading and writing .ctrl3d files
add_subdirectory(net)    # servers for the PLC: OPC UA (virtual commissioning)
add_subdirectory(view)   # software renderer and picking for the 3D view; no Qt
add_subdirectory(mcp)    # Model Context Protocol server: lets AI agents drive a session
add_subdirectory(cli)    # headless command line tool, hosts the MCP server

if(NOT CTRL3D_BUILD_APP STREQUAL "OFF")
  if(CTRL3D_BUILD_APP STREQUAL "ON")
    find_package(Qt6 REQUIRED COMPONENTS Widgets Svg OpenGL OpenGLWidgets PrintSupport Network)
  else()
    find_package(Qt6 QUIET COMPONENTS Widgets Svg OpenGL OpenGLWidgets PrintSupport Network)
  endif()
  if(Qt6_FOUND)
    add_subdirectory(app)
  else()
    message(STATUS "ctrl3CAD: Qt 6 not found, the desktop application is not built")
  endif()
endif()

if(CTRL3D_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
