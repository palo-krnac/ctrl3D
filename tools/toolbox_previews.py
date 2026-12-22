#!/usr/bin/env python3
"""Draws the pictures of the library parts (app/resources/toolbox/<kind>.png).

Every kind of the toolbox is made in a typical size through the MCP server
of the command line program, a profile is extruded to a short bar, and the
part is rendered. Run it after adding a kind, from the top of the repository:

    python3 tools/toolbox_previews.py build/full/cli/ctrl3d-cli
    python3 tools/toolbox_previews.py build/full/cli/ctrl3d-cli --piping   (the piping parts only)
    python3 tools/toolbox_previews.py build/full/cli/ctrl3d-cli --only flat_bar,i_beam_n   (those kinds only)

The pictures are written uncompressed; pack them afterwards, for example
with ImageMagick: mogrify -strip -define png:compression-level=9 *.png
"""
import json
import os
import subprocess
import sys

TYPICAL = {
    "ball_bearing": "6204", "insert_bearing": "205", "pillow_block": "205", "flange_unit_4": "205",
    "flange_unit_2": "205", "take_up_unit": "205", "i_beam": "100", "wide_beam_a": "100",
    "wide_beam_b": "100", "channel": "100", "channel_n": "100", "equal_angle": "50 x 5",
    "unequal_angle": "60 x 40 x 5", "square_tube": "40 x 40 x 3", "rect_tube": "60 x 40 x 3",
    "round_tube": "48.3 x 3.2", "wide_beam_m": "100", "i_beam_n": "100", "square_tube_hot": "50 x 50 x 4",
    "rect_tube_hot": "80 x 40 x 4", "flat_bar": "60 x 10", "external_circlip": "20", "internal_circlip": "20",
    "stepper_motor": "NEMA 23", "servo_motor": "60 - 400 W", "planetary_gearbox": "60 - i 5",
}
LENGTHS = {"set_screw": 16, "set_screw_cone": 16, "hex_bolt_partial": 50, "stepper_motor": 56}


def call(number, name, arguments):
    return {"jsonrpc": "2.0", "id": number, "method": "tools/call",
            "params": {"name": name, "arguments": arguments}}


def run(cli, messages):
    text = "\n".join(json.dumps(m) for m in [{"jsonrpc": "2.0", "id": 0, "method": "initialize", "params": {}}] + messages)
    out = subprocess.run([cli, "mcp"], input=text + "\n", capture_output=True, text=True, check=True).stdout
    return [json.loads(line) for line in out.strip().split("\n")]


def main(only=None):
    cli = sys.argv[1] if len(sys.argv) > 1 else "build/full/cli/ctrl3d-cli"
    folder = os.path.join("app", "resources", "toolbox")
    os.makedirs(folder, exist_ok=True)
    kinds = run(cli, [call(1, "toolbox_list", {})])[-1]["result"]["structuredContent"]["kinds"]
    for entry in kinds:
        kind, sizes = entry["kind"], entry["sizes"]
        if only and kind not in only:
            continue
        size = TYPICAL.get(kind) or ("M8" if "M8" in sizes else "8" if "8" in sizes else sizes[len(sizes) // 2])
        if size not in sizes:
            size = sizes[len(sizes) // 2]
        arguments = {"kind": kind, "size": size}
        if entry["hasLength"]:
            arguments["length"] = LENGTHS.get(kind, 30)
        messages = [call(1, "toolbox_part", arguments)]
        if entry["sketchOnly"]:
            made = run(cli, messages)[-1]["result"]["structuredContent"]
            sketches = [f["id"] for f in made.get("document", made).get("features", []) if f.get("type") == "Sketch"]
            messages.append(call(2, "extrude", {"sketch": sketches[-1], "depth": 120}))
        target = os.path.abspath(os.path.join(folder, kind + ".png"))
        messages.append(call(3, "render", {"path": target, "width": 192, "height": 192, "samples": 64,
                                           "floor": False, "perspective": False}))
        result = run(cli, messages)[-1]["result"]
        print(kind, size, "failed: " + result["content"][0]["text"] if result.get("isError") else "ok")
    if not only:
        pictures_of_piping(cli, folder)


# The piping parts in a typical size: piping_<kind>.png.
PIPING = {
    "pipe": {"standard": "en10220", "size": "DN100", "length": "160"},
    "elbow": {"size": "DN100"},
    "tee": {"size": "DN100", "branch": "DN65"},
    "reducer": {"size": "DN100", "small": "DN65"},
    "cap": {"size": "DN100"},
    "stub_end": {"size": "DN100"},
    "flange": {"size": "DN100"},
    "gasket": {"size": "DN100", "type": "ff"},
    "studs": {"size": "DN100"},
    "valve": {"size": "DN100", "type": "gate"},
    "support": {"size": "DN100", "type": "clamp"},
    "plastic_fitting": {"standard": "pe-ef", "type": "tee", "size": "63"},
    "threaded_fitting": {"type": "elbow90", "size": "1"},
    "press_fitting": {"type": "elbow90", "size": "22"},
    "bent_pipe": {"size": "DN50"},
    "olet": {"type": "weldolet"},
    "expansion_joint": {"size": "DN100"},
    "instrument": {"type": "gauge"},
    "rack_member": {"profile": "hea", "size": "160", "length": "300"},
    "equipment": {"type": "pump", "size": "50-160"},
    "spring": {"type": "variable", "mount": "riser", "size": "7"},
    "tray": {"type": "perforated", "width": "200", "height": "60", "length": "600"},
    "tray_fitting": {"fitting": "flat", "width": "200", "height": "60"},
    "tray_support": {"support": "ceiling", "width": "200", "height": "60", "rod": "300"},
    "access_platform": {"length": "1500", "width": "1000", "legs": "1000"},
    "access_stair": {"height": "1500", "width": "800"},
    "access_ladder": {"height": "3500"},
    "access_rail": {"length": "1500"},
    "duct": {"diameter": "315", "length": "800"},
    "duct_fitting": {"fitting": "tee", "diameter": "315", "branch": "200"},
    "duct_damper": {"shape": "rect", "width": "400", "height": "300", "damper": "motor"},
    "duct_terminal": {"diameter": "200"},
    "duct_hanger": {"shape": "rect", "width": "400", "height": "200", "rod": "300"},
    "cone_fitting": {"standard": "iso8434-1-l", "type": "tee", "size": "15"},
    "hose": {"type": "2sn", "size": "DN12", "length": "400"},
    "panel_enclosure": {"mounting": "wall", "width": "600", "height": "800", "depth": "250"},
    "panel_rail": {"length": "300"},
    "panel_duct": {"width": "60", "height": "60", "length": "300"},
    "panel_device": {"device": "mcb_3p"},
    "power_unit": {},
    "linear_rail": {"size": "20", "length": "240"},
    "linear_carriage": {"size": "20", "type": "flange"},
    "linear_screw": {"diameter": "16", "lead": "5", "length": "260", "groove": "modelled"},
    "linear_nut": {"diameter": "16", "lead": "5"},
    "linear_support": {"type": "fixed", "size": "12"},
    "linear_plate": {"length": "200", "width": "150", "thickness": "15"},
    "drive_motor": {"power": "4", "mounting": "foot"},
    "drive_servo": {"power": "0.75"},
    "drive_coupling": {"size": "24"},
    "drive_gearbox": {"size": "80", "ratio": "10"},
    "insulation": {"path": "0 0 0;0 300 0;300 300 0", "outside": "60.3", "thickness": "40", "radius": "150"},
}


def pictures_of_piping(cli, folder):
    kinds = run(cli, [call(1, "piping_list", {})])[-1]["result"]["structuredContent"]["kinds"]
    for entry in kinds:
        kind = entry["kind"]
        target = os.path.abspath(os.path.join(folder, "piping_" + kind + ".png"))
        messages = [call(1, "piping_part", {"kind": kind, "choice": PIPING.get(kind, {})}),
                    call(3, "render", {"path": target, "width": 192, "height": 192, "samples": 64,
                                       "floor": False, "perspective": False})]
        result = run(cli, messages)[-1]["result"]
        print("piping", kind, "failed: " + result["content"][0]["text"] if result.get("isError") else "ok")


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[2] == "--piping":
        pictures_of_piping(sys.argv[1], os.path.join("app", "resources", "toolbox"))
    elif len(sys.argv) > 3 and sys.argv[2] == "--only":
        main(sys.argv[3].split(","))
    else:
        main()
