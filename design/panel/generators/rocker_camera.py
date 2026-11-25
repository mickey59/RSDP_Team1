from pathlib import Path

import cadquery as cq

from . import panel


OUTPUT_DIR = Path(__file__).resolve().parents[1] / "rocker_camera_design"
ROCKER_STEP = (panel.DESIGN_ROOT / "cad" / "RoverCadFiles" / "CAD files" /
               "[30] Rocker" / "Rocker.step")
THICKNESS = panel.THICKNESS
SLOT_WIDTH = panel.JOINT_SLOT_WIDTH
SLOT_LENGTH = 11.8
SIDE_X = 29.0
BACK_Y = 28.5
TAB_POSITIONS = (-17.0, 17.0)
BACK_TAB_POSITIONS = (-13.0, 13.0)
FASTENER_Y = -12.0
ROCKER_X = 0.310
ROCKER_Y = 105.0
ROCKER_TOP = 9.89


def tabbed_wall(width, height, tab_positions):
    points = [(-width / 2, 0)]
    for position in tab_positions:
        points.extend([(position - 6, 0), (position - 6, -THICKNESS),
                       (position + 6, -THICKNESS), (position + 6, 0)])
    points.extend([(width / 2, 0), (width / 2, height)])
    for position in reversed(tab_positions):
        points.extend([(position + 6, height), (position + 6, height + THICKNESS),
                       (position - 6, height + THICKNESS), (position - 6, height)])
    points.append((-width / 2, height))
    return cq.Workplane("XY").polyline(points).close().extrude(THICKNESS)


def horizontal_plate(top, cut_paths=True):
    plate = cq.Workplane("XY").rect(70, 70).extrude(THICKNESS)
    adjustment = 0.0 if cut_paths else 2 * panel.KERF_PER_SIDE
    for x in (-SIDE_X, SIDE_X):
        for y in TAB_POSITIONS:
            cutter = (cq.Workplane("XY").center(x, y)
                      .rect(SLOT_WIDTH + adjustment, SLOT_LENGTH + adjustment)
                      .extrude(THICKNESS))
            plate = plate.cut(cutter)
    for x in BACK_TAB_POSITIONS:
        cutter = (cq.Workplane("XY").center(x, BACK_Y)
                  .rect(SLOT_LENGTH + adjustment, SLOT_WIDTH + adjustment)
                  .extrude(THICKNESS))
        plate = plate.cut(cutter)
    for x in (-10.0, 10.0):
        radius = 5.0 if top else 2.75
        cutter = cq.Workplane("XY").center(x, FASTENER_Y).circle(radius).extrude(THICKNESS)
        plate = plate.cut(cutter)
    if top:
        radius = 3.15 if cut_paths else 3.15 + panel.KERF_PER_SIDE
        plate = plate.cut(cq.Workplane("XY").circle(radius).extrude(THICKNESS))
    return plate


def assembled_parts(height):
    bottom = horizontal_plate(False, cut_paths=False).val()
    top = horizontal_plate(True, cut_paths=False).val().translate((0, 0, THICKNESS + height))
    side = tabbed_wall(60, height, TAB_POSITIONS).val()
    sides = [side.rotate((0, 0, 0), (1, 0, 0), 90)
             .rotate((0, 0, 0), (0, 0, 1), 90)
             .translate((x - THICKNESS / 2, 0, THICKNESS))
             for x in (-SIDE_X, SIDE_X)]
    back = (tabbed_wall(55, height, BACK_TAB_POSITIONS).val()
            .rotate((0, 0, 0), (1, 0, 0), 90)
            .translate((0, BACK_Y + THICKNESS / 2, THICKNESS)))
    return {"base": bottom, "side_left": sides[0], "side_right": sides[1],
            "back": back, "top": top}


def main():
    OUTPUT_DIR.mkdir(exist_ok=True)
    rocker = cq.importers.importStep(str(ROCKER_STEP)).val()
    for height in (100,):
        output = OUTPUT_DIR / f"height_{height}mm"
        output.mkdir(exist_ok=True)
        cut_parts = (("base", horizontal_plate(False), 1),
                     ("side_cut_two", tabbed_wall(60, height, TAB_POSITIONS), 2),
                     ("back", tabbed_wall(55, height, BACK_TAB_POSITIONS), 1),
                     ("top", horizontal_plate(True), 1))
        for name, part, quantity in cut_parts:
            cq.exporters.export(part.faces(">Z"), str(output / f"{name}.dxf"))
        previous_output = panel.OUTPUT_DIR
        try:
            panel.OUTPUT_DIR = output
            panel.write_mockup_pdf([(name, quantity) for name, _, quantity in cut_parts])
        finally:
            panel.OUTPUT_DIR = previous_output
        assembly = cq.Assembly(name=f"rocker_camera_{height}mm")
        for name, part in assembled_parts(height).items():
            assembly.add(part, name=name)
        assembly.export(str(output / "mount.step"))
        preview = cq.Assembly(name=f"rocker_camera_preview_{height}mm")
        preview.add(rocker, name="rocker_reference")
        for name, part in assembled_parts(height).items():
            preview.add(part.translate((ROCKER_X, ROCKER_Y, ROCKER_TOP)), name=name)
        camera = (cq.Workplane("XY").box(105, 25, 25, centered=(True, True, False))
                  .translate((ROCKER_X, ROCKER_Y, ROCKER_TOP + 2 * THICKNESS + height)).val())
        preview.add(camera, name="camera_envelope_approximate")
        preview.export(str(output / "rocker_preview.step"))
    print(f"Rocker camera fit-check files written to {OUTPUT_DIR}")


if __name__ == "__main__":
    main()