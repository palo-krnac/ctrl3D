set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

qt_add_executable(ctrl3d
  src/main.cpp
  src/MainWindow.h
  src/MainWindow.cpp
  src/MainWindowDrawing.cpp
  src/MainWindowRoute.cpp
  src/MainWindowCables.cpp
  src/MainWindowClashes.cpp
  src/MainWindowFlow.cpp
  src/MainWindowPanel.cpp
  src/MainWindowLinear.cpp
  src/MainWindowMotion.cpp
  src/MainWindowSensors.cpp
  src/MainWindowSizing.cpp
  src/MainWindowStudy.cpp
  src/MainWindowTimeline.cpp
  src/MotionTimeline.cpp
  src/MainWindowRobot.cpp
  src/MainWindowRobotProgram.cpp
  src/MainWindowRos.cpp
  src/MainWindowRobotLink.cpp
  src/MainWindowSignals.cpp
  src/MainWindowVirtualDrive.cpp
  src/MainWindowCommissioning.cpp
  src/MainWindowGCode.cpp
  src/MainWindowGear.cpp
  src/MainWindowJoint.cpp
  src/MainWindowBill.cpp
  src/MainWindowWeldment.cpp
    src/MainWindowSteel.cpp
  src/RosBridge.cpp
  src/VideoWriter.cpp
  src/MainWindowRack.cpp
  src/DrawingWidget.h
  src/DrawingWidget.cpp
  src/NestDialog.h
  src/NestDialog.cpp
  src/TitleBlockDialog.h
  src/TitleBlockDialog.cpp
  src/Viewport.h
  src/Viewport.cpp
  src/Theme.h
  src/Theme.cpp
  src/Icons.h
  src/Icons.cpp
  src/Settings.h
  src/Settings.cpp
  src/SettingsDialog.h
  src/SettingsDialog.cpp
  src/RenderDialog.h
  src/RenderDialog.cpp
  src/Translator.h
  src/Translator.cpp
  src/Units.h
  src/Units.cpp
  resources/resources.qrc
)

# The robot library (ROS-Industrial models, about 30 MB of meshes) as a resource of its own.
set_source_files_properties(resources/robots.qrc PROPERTIES SKIP_AUTORCC ON)
qt_add_big_resources(CTRL3D_ROBOT_RESOURCES resources/robots.qrc)
target_sources(ctrl3d PRIVATE ${CTRL3D_ROBOT_RESOURCES})

find_package(Threads REQUIRED)
target_link_libraries(ctrl3d PRIVATE
  ctrl3d::core
  ctrl3d::geom
  ctrl3d::io
  ctrl3d::view
  Qt6::Widgets
  Qt6::Svg
  Qt6::OpenGL
  Qt6::OpenGLWidgets
  Qt6::PrintSupport
  Qt6::Network
  Threads::Threads
)

if(TARGET ctrl3d_net)
  target_link_libraries(ctrl3d PRIVATE ctrl3d_net)
endif()
if(WIN32)
  target_link_libraries(ctrl3d PRIVATE mfplat mfreadwrite mfuuid ole32)
endif()

set_target_properties(ctrl3d PROPERTIES
  OUTPUT_NAME "ctrl3D"
  WIN32_EXECUTABLE ON
  MACOSX_BUNDLE ON
)
