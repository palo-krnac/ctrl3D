# MCP: driving the program from an AI agent

`ctrl3d-cli mcp` runs a Model Context Protocol server on standard input and output. An agent reads the feature tree through it and changes it with the same commands as the window, with undo and redo. The server runs by itself, without the window.

In the settings of your MCP client give the command:

```
<path>/ctrl3d-cli mcp
```

The server lists all its tools with their parameters. The main ones:

| Area | Tools |
| --- | --- |
| Document | `get_document`, `new_document`, `save_document`, `open_document`, `get_properties`, `set_properties`, `kernel_info` |
| Feature tree | `add_feature`, `remove_feature`, `rename_feature`, `move_feature`, `set_suppressed`, `set_param`, `undo`, `redo`, `get_model` (rebuilds and reports volume, faces, edges and errors) |
| [Parts](parts.md) | `add_sketch`, `add_plane`, `extrude`, `cut`, `revolve`, `sweep`, `loft`, `hole`, `fillet`, `chamfer`, `shell`, `draft`, `linear_pattern`, `circular_pattern`, `mirror`, `list_materials`, `set_appearance`, `set_face_color` |
| [Assemblies](assemblies.md) | `new_assembly`, `add_component`, `set_component`, `remove_component`, `add_mate`, `remove_mate`, `collisions`, `clashes` |
| Exchange | `import_step`, `import_step_assembly`, `import_freecad`, `export_step`, `export_stl`, `export_ifc`, `export_nc` |
| [Sheet metal](sheet-metal.md) | `base_flange`, `sheet_from_body`, `edge_flange`, `sketched_bend`, `form`, `flat_pattern`, `export_flat_pattern`, `nest_parts` |
| [Steel](steel.md) | `structural_member`, `end_cap`, `gusset`, `cut_list`, `weldment_assembly`, `section_properties`, `steel_check`, `steel_hall` and the joint checks |
| [Library](library.md) | `toolbox_list`, `toolbox_part`, `gear`, `gear_table`, `linear_axis`, `linear_check` |
| [Plant](plant.md) | `piping_list`, `piping_part`, `route_fields`, `pipe_route`, `pipe_rack`, `cable_schedule`, `layout_drawing`, `hydraulic_schematic`, `panel_layout`, `panel_drawing` and the checks of routes |
| [Drawings](drawings.md) | `new_drawing`, `add_drawing_view`, `add_section_view`, `add_dimension`, `add_note`, `set_sheet`, `export_drawing` and others |
| [Motion](motion.md) | `add_joint`, `set_joints`, `reach`, `save_pose`, `set_pose`, `go_to_pose`, `check_motion`, `motion`, `motion_sizing`, `motion_schematic`, `motion_study`, `motion_video`, `sensors`, `sensor_axis`, `signal_bus`, `virtual_drive`, `commissioning`, `gcode` |
| [Robots](robots.md) | `robots`, `place_robot`, `robot_move`, `robot_program`, `robot_program_export`, `robot_plan`, `robot_curve`, `robot_cycle`, `robot_gcode`, `robot_paint` and others |
| [Render](render.md) | `render` |
