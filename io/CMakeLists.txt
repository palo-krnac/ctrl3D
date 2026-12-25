add_library(ctrl3d_io STATIC
  src/DocumentFile.cpp
  src/Dxf.cpp
  src/GearFiles.cpp
  src/JointFiles.cpp
  src/FreeCadImport.cpp
  src/PipeRouteFiles.cpp
  src/RobotFiles.cpp
  src/SignalFiles.cpp
  src/Zip.cpp
  src/BillSheets.cpp
  src/Xlsx.cpp
)
add_library(ctrl3d::io ALIAS ctrl3d_io)

target_include_directories(ctrl3d_io PUBLIC include)
target_link_libraries(ctrl3d_io
  PUBLIC ctrl3d::core
  PRIVATE nlohmann_json::nlohmann_json)
