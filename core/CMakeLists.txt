add_library(ctrl3d_core STATIC
  src/Document.cpp
  src/Drawing.cpp
  src/Nesting.cpp
  src/Assembly.cpp
  src/MateSolver.cpp
  src/History.cpp
  src/Material.cpp
  src/Sketch.cpp
  src/SketchSolver.cpp
  src/SketchTrim.cpp
  src/SketchTools.cpp
  src/SheetMetal.cpp
  src/Weldment.cpp
  src/DriveSizing.cpp
  src/Toolbox.cpp
  src/SteelJoint.cpp
  src/SteelJointModel.cpp
  src/JointReport.cpp
  src/Piping.cpp
  src/PipingFlanges.cpp
  src/PipeRoute.cpp
  src/PipingValves.cpp
  src/PipeSpools.cpp
  src/PipeFlow.cpp
  src/PipeExpansion.cpp
  src/PipePcf.cpp
  src/PipePid.cpp
  src/PipeRack.cpp
  src/PipeAutoRoute.cpp
  src/PipeSprings.cpp
  src/CableTray.cpp
  src/Duct.cpp
  src/Panel.cpp
  src/Linear.cpp
  src/Motion.cpp
  src/MotionTime.cpp
  src/MotionStudy.cpp
  src/GCode.cpp
  src/Gear.cpp
  src/GCodeJob.cpp
  src/Robot.cpp
  src/RobotProgram.cpp
  src/RobotDrivers.cpp
  src/Signals.cpp
  src/VirtualDrive.cpp
  src/Modbus.cpp
  src/Sensor.cpp
  src/Cables.cpp
  src/PipeWall.cpp
  src/PipeIsometric.cpp
)
add_library(ctrl3d::core ALIAS ctrl3d_core)

target_include_directories(ctrl3d_core PUBLIC include)
target_compile_definitions(ctrl3d_core PUBLIC
  CTRL3D_VERSION="${PROJECT_VERSION}"
)
