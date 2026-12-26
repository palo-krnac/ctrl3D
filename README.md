# ctrl3CAD

A free mechanical 3D CAD program for Windows, Linux and macOS: parts, assemblies, drawings, sheet metal, weldments and steel structures, piping, motion and robots in one program. It handles the way mechanical engineers are used to, runs on Qt 6 and Open CASCADE, and everything in it can also be driven by an AI agent or a script over MCP.

State: version 0.2.0, under active development. Until 1.0 every release is a pre-release.

Licence: **GNU LGPL 2.1 or later**. Author: Palo Krnáč.

## What it does

| Area | In short | Manual |
| --- | --- | --- |
| Parts | Constrained sketches, extrudes, cuts, revolves, sweeps, lofts, holes, threads, ribs, shells, drafts, patterns | [Parts](docs/parts.md) |
| Assemblies | Mates to faces, edges and corners, STEP assemblies taken apart, FreeCAD import, interference check | [Assemblies](docs/assemblies.md) |
| Drawings | Views, sections, dimensions, tolerances, parts lists by ISO, ASME, DIN, STN or JIS; PDF, DXF, DWG, SVG | [Drawings](docs/drawings.md) |
| Sheet metal | Flanges, hems, forms, bends, flat patterns of own and imported parts, nesting | [Sheet metal](docs/sheet-metal.md) |
| Steel | Weldments, whole steel halls to the Eurocodes, joint checks, NC files, IFC4 | [Steel](docs/steel.md) |
| Standard parts | Fasteners, bearings, sections, motors, gearboxes, linear motion, sensors, gears | [Library](docs/library.md) |
| Plant | Pipe routes with isometrics, stress checks and P&ID, ducts, cable trays, hydraulics, electrical panels | [Plant](docs/plant.md) |
| Motion | Joints, drives and their sizing, sensors, G-code, virtual commissioning with a real PLC | [Motion](docs/motion.md) |
| Robots | 79 robots, programs with collision-free paths, export for 14 controllers, ROS | [Robots](docs/robots.md) |
| Render | Path-traced pictures of parts and assemblies | [Render](docs/render.md) |
| Automation | The MCP server | [MCP](docs/mcp.md) |

Settings, languages and units are described in [Settings](docs/settings.md). What changed in each version is in the [changelog](CHANGELOG.md).

## Building

### Core and tests only (no Qt, no Open CASCADE)

CMake 3.24 or later and a C++20 compiler are enough.

```
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

### The whole program

You need:

1. **Qt 6.10** (Widgets and Svg), from the Qt Online Installer or `aqtinstall`.
2. **vcpkg**, with the environment variable `VCPKG_ROOT` pointing to it. It builds Open CASCADE and Catch2 from `vcpkg.json`.
3. Windows: Visual Studio 2022 with C++. Linux: GCC 13 or Clang 16, or later. macOS: Xcode 15 or later.

```
cmake --preset full -DCMAKE_PREFIX_PATH=<path to Qt, e.g. C:/Qt/6.10.0/msvc2022_64>
cmake --build --preset full
```

The first build takes long, because vcpkg compiles Open CASCADE.

## Source layout

| Folder | What it holds | Depends on |
| --- | --- | --- |
| `core/` | The document, the feature tree and the calculations. Plain C++20, no Qt and no Open CASCADE. | nothing |
| `geom/` | The geometry interface (`Kernel.h`) and what is built on it. The only place that calls Open CASCADE. | `core` |
| `io/` | Reading and writing files | `core` |
| `net/` | OPC UA and the other connections | `core` |
| `view/` | Software renderer, picking of faces and edges, cameras. No Qt. | `geom` |
| `mcp/` | The Model Context Protocol server over the document. No Qt. | `core`, `geom` |
| `cli/` | `ctrl3d-cli`, the tool without a window that runs the MCP server | `mcp` |
| `app/` | The desktop program in Qt 6 | all of the above |
| `tests/` | Unit tests (Catch2) | all but `app` |

A layer calls only the layers below it. Open CASCADE headers must not appear outside `geom/src/`.

## Translations

The program's own language is English: that is how the texts stand in the source. Every other language is a table `app/resources/i18n/<code>.json` that gives each English text its translation: Slovak, Czech, German, Spanish, French, Hungarian, Italian and Polish. `python3 tools/i18n.py check` lists what a table lacks; CI wants all of them complete. The translations other than Slovak have not been checked by native speakers, so corrections are welcome.

## Releases

The version is in `CMakeLists.txt` (`project(ctrl3D VERSION …)`) and in Help > About.

To release: raise the version in `CMakeLists.txt`, add its section to `CHANGELOG.md`, merge to `main` and tag `main` as `vX.Y.Z`. CI builds the program from the tag, checks that tag and version agree, and publishes a GitHub release with the Windows installer, a portable package and the notes from the changelog. Files, the executable and the installer keep the program's first name, ctrl3D, and so do the file extensions. The installer (Inno Setup, `tools/installer/ctrl3D.iss`) is also built in every CI run and is among its artifacts.

## Licence

Copyright © 2026 Palo Krnáč

ctrl3CAD is free software: you can redistribute it and modify it under the terms of the GNU Lesser General Public License as published by the Free Software Foundation, version 2.1 or (at your option) any later version. It comes without any warranty. The full text is in [LICENSE](LICENSE). The models, drawings and other files you make with the program are yours.

Third-party parts:

- Tabler Icons, MIT: `app/resources/icons/LICENSE-tabler.txt`
- Robot models from ROS-Industrial and the makers, their licences and sources: `app/resources/robots/README.md`
- open62541 (OPC UA), MPL 2.0: `third_party/open62541/LICENSE`
- Mbed TLS (encryption for OPC UA, fetched by CMake), Apache 2.0
