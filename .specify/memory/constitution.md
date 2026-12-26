# ctrl3CAD: principles of the project

They hold for every specification, plan and task in `specs/`. When something conflicts with them, they win.

## I. The program is fast
Every function has to stay fast in a large assembly. Heavy calculations run outside the main thread, the
display has levels of detail, a simulation can be sped up and stepped. A slowdown is a defect, not a property.

## II. Exact geometry, full resolution
Models are exact (B-rep, Open CASCADE), never simplified stand-ins. Teeth are a real involute, a thread is a
real thread. Speed is solved in the display, not by cutting down the model.

## III. Everything is in the library
Everything that can be inserted (a part, drive, sensor, robot) is in the library with its parameters, preview
and properties for the parts list. The generated part is the basis; a maker's model (STEP) can replace it
without losing its connections (ports, axes, properties).

## IV. One model, many views
The 3D assembly, the diagrams (P&ID, hydraulic, motion, electrical through plan32) and the calculations are
views of the same model. A change in one shows in the others. Diagrams are generated from the model.

## V. Standards
Where a standard exists, we follow it and name it (ISO, EN, IEC). Calculations have a source and are verified
by a test against a known example.

## VI. Handles like mainstream mechanical CAD
Controls, terms and procedures as in mainstream mechanical CAD programs. Names of other products are not
given as a model in the program or in the repository.

## VII. Tests and translations
Every change has tests (Catch2) in both builds (Open CASCADE and NullKernel). Texts in the program are English
and all 8 translations (sk, cs, de, es, fr, hu, it, pl) are always complete
(`python3 tools/i18n.py check --strict`). Icons in the Tabler style, black and white.

## VIII. Drivable over MCP
Every function is also available as an MCP tool, so that it can be scripted and tested without the window.

## IX. Open connections
Controls (PLC, robots, CNC) connect through open or documented interfaces (OPC UA, Modbus TCP, IEC 61131-3,
PLCopen, G-code ISO 6983). Licensed runtimes of others (CODESYS, SIMATIC PLCSIM) are optional adapters, never
a condition.

## X. Way of working
Work goes in small steps in PRs, each building on the one before. The author merges them. Every step ends with
something to see: pictures, a drawing, a video.

## XI. Language
Everything in the repository is in English: code, documentation, commits, pull requests and release notes.
