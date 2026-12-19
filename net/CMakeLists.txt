# Servers for the PLC: OPC UA for virtual commissioning. Built when CTRL3D_OPCUA is on.
if(TARGET ctrl3d_open62541)
  add_library(ctrl3d_net STATIC src/OpcUa.cpp)
  target_include_directories(ctrl3d_net PUBLIC include)
  target_link_libraries(ctrl3d_net PUBLIC ctrl3d_geom PRIVATE ctrl3d_open62541)
  target_compile_definitions(ctrl3d_net PUBLIC CTRL3D_HAS_OPCUA=1)
endif()
