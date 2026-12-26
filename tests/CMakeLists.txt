find_package(Catch2 3 CONFIG QUIET)
if(NOT Catch2_FOUND)
  include(FetchContent)
  FetchContent_Declare(Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.5.4
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(Catch2)
  list(APPEND CMAKE_MODULE_PATH ${catch2_SOURCE_DIR}/extras)
endif()

add_executable(ctrl3d_tests
  test_assembly.cpp
  test_ifc.cpp
  test_collision.cpp
  test_document.cpp
  test_drawing.cpp
  test_nesting.cpp
  test_follow.cpp
  test_freecad.cpp
  test_history.cpp
  test_io.cpp
  test_kernel.cpp
  test_mcp.cpp
  test_measure.cpp
  test_raster.cpp
  test_camera.cpp
  test_render.cpp
  test_sketch.cpp
  test_sheetmetal.cpp
  test_solver.cpp
  test_drive.cpp
  test_toolbox.cpp
  test_steeljoint.cpp
  test_steelhall.cpp
  test_sensor.cpp
  test_motion_time.cpp
  test_motion_study.cpp
  test_pose_motion.cpp
  test_robot.cpp
  test_urdf.cpp
  test_robot_program.cpp
  test_robot_drivers.cpp
  test_signals.cpp
  test_virtual_drive.cpp
  test_modbus.cpp
  test_gcode.cpp
  test_gear.cpp
  test_curve.cpp
  test_piping.cpp
  test_weldment.cpp
)
target_link_libraries(ctrl3d_tests PRIVATE ctrl3d::core ctrl3d::geom ctrl3d::io ctrl3d::mcp ctrl3d::view
  nlohmann_json::nlohmann_json Catch2::Catch2WithMain)

if(TARGET ctrl3d_net)
  target_sources(ctrl3d_tests PRIVATE test_opcua.cpp)
  target_link_libraries(ctrl3d_tests PRIVATE ctrl3d_net)
endif()

include(Catch)
catch_discover_tests(ctrl3d_tests)

# The robot library in the source tree.
target_compile_definitions(ctrl3d_tests PRIVATE CTRL3D_TEST_ROBOTS="${CMAKE_SOURCE_DIR}/app/resources/robots")
