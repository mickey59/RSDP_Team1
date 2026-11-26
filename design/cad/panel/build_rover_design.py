import argparse
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET


PANEL_DIR = Path(__file__).resolve().parent
OUTPUT_DIR = PANEL_DIR / "rover_panel_design"
PANEL_DECK_CAD_Z = 20.361


def make_part_solid(cq, part, thickness):
    outline = part.shapes[0]
    if outline[0] == "poly":
        solid = cq.Workplane("XY").polyline(outline[1]).close().extrude(thickness)
    elif outline[0] == "rect":
        _, x, y, width, height = outline
        solid = (cq.Workplane("XY").center(x + width / 2, y + height / 2)
                 .rect(width, height).extrude(thickness))
    else:
        raise ValueError(f"Unsupported outer shape for {part.name}: {outline[0]}")

    for shape in part.shapes[1:]:
        if shape[0] == "rect":
            _, x, y, width, height = shape
            cutter = (cq.Workplane("XY").center(x + width / 2, y + height / 2)
                      .rect(width, height).extrude(thickness + 2)
                      .translate((0, 0, -1)))
        elif shape[0] == "rrect":
            _, cx, cy, length, width, angle = shape
            cutter = (cq.Workplane("XY").center(cx, cy).rect(length, width)
                      .extrude(thickness + 2)
                      .rotate((cx, cy, 0), (cx, cy, 1), angle)
                      .translate((0, 0, -1)))
        else:
            raise ValueError(f"Unsupported cut shape for {part.name}: {shape[0]}")
        solid = solid.cut(cutter)
    return solid.val()


def side_attachment_transform(panel, ramp, mouth_y):
    tongue_tip_y = panel.FRONT - panel.TONGUE_LENGTH
    return mouth_y + ramp.TOTAL_LENGTH / 2, tongue_tip_y - ramp.BASE_WIDTH / 2


def add_ramp_to_assembly(assembly, cq, panel, ramp):
    ramp_parts = {
        part.name: make_part_solid(cq, part, ramp.WOOD_THICKNESS)
        for part in ramp.build_ramp_parts(cut_paths=False)
    }
    tongue_tip_y = panel.FRONT - panel.TONGUE_LENGTH
    apron_front_y = tongue_tip_y + 2 * panel.THICKNESS
    mouth_y = apron_front_y - ramp.TOTAL_LENGTH
    deck_z_offset = PANEL_DECK_CAD_Z - ramp.ROVER_DECK_HEIGHT
    turn_x, turn_y = side_attachment_transform(panel, ramp, mouth_y)

    def add_sideways(shape, name):
        """Turn the ramp across the rover and align its side wall to the tongue."""
        shape = shape.rotate((0, 0, 0), (0, 0, 1), 90)
        shape = shape.translate((turn_x, turn_y, 0))
        assembly.add(shape, name=name)

    base = (ramp_parts["BASE"].rotate((0, 0, 0), (0, 0, 1), 90)
            .translate((ramp.BASE_WIDTH / 2, mouth_y - ramp.JUNCTION_MEAT,
                        deck_z_offset + ramp.COLLECTION_HEIGHT - ramp.WOOD_THICKNESS)))
    add_sideways(base, "ramp_collection_floor")

    for side, x in (("left", -ramp.BASE_WIDTH / 2 + 1.5 * ramp.WOOD_THICKNESS),
                    ("right", ramp.BASE_WIDTH / 2 - ramp.WOOD_THICKNESS / 2)):
        wall = (ramp_parts[f"SIDE WALL {'A' if side == 'left' else 'B'}"]
                .rotate((0, 0, 0), (0, 0, 1), 90)
                .rotate((0, 0, 0), (0, 1, 0), -90)
                .translate((x, mouth_y,
                            deck_z_offset + ramp.COLLECTION_HEIGHT + ramp.WALL_TOP)))
        add_sideways(wall, f"ramp_side_{side}")

    angle = ramp.RAMP_ANGLE
    ramp_floor = (ramp_parts["RAMP"].rotate((0, 0, 0), (0, 0, 1), 90)
                  .rotate((0, 0, 0), (1, 0, 0), math.degrees(angle))
                  .translate((ramp.RAMP_WIDTH / 2,
                              mouth_y + ramp.FLAT_LENGTH + ramp.WOOD_THICKNESS
                              * math.sin(angle),
                              deck_z_offset + ramp.COLLECTION_HEIGHT
                              - ramp.WOOD_THICKNESS * math.cos(angle))))
    add_sideways(ramp_floor, "ramp_slope")

    stop = (ramp_parts["BOTTOM STOP"].rotate((0, 0, 0), (1, 0, 0), 90)
            .translate((-ramp.RAMP_WIDTH / 2,
                mouth_y + ramp.WOOD_THICKNESS / 2,
                        deck_z_offset + ramp.COLLECTION_HEIGHT)))
    add_sideways(stop, "ramp_bottom_stop")

    curtain = (ramp_parts["CURTAIN"].rotate((0, 0, 0), (1, 0, 0), -90)
               .translate((-ramp.RAMP_WIDTH / 2,
                           tongue_tip_y,
                           deck_z_offset + ramp.DEPOSIT_HEIGHT)))
    assembly.add(curtain, name="ramp_attachment_curtain")


def write_ramp_panel_preview(cq, panel, ramp):
    assembly = cq.Assembly(name="ramp_panel")
    panel_solids = cq.importers.importStep(
        str(OUTPUT_DIR / "panel.step")).solids().vals()
    panel_parts = cq.Compound.makeCompound(
        [solid.translate((0, 0, PANEL_DECK_CAD_Z)) for solid in panel_solids])
    assembly.add(panel_parts, name="panel")
    add_ramp_to_assembly(assembly, cq, panel, ramp)
    output_path = OUTPUT_DIR / "ramp_panel_preview.step"
    assembly.export(str(output_path))
    print(f"Rover-free ramp and panel preview written to {output_path}")


def write_combined_preview(cq, panel, ramp, rover_step):
    rover_solids = cq.importers.importStep(str(rover_step)).solids().vals()
    rover = cq.Compound.makeCompound(rover_solids)
    assembly = cq.Assembly(name="rover_ramp_panel")
    assembly.add(rover, name="leo_rover")

    preview_solids = cq.importers.importStep(
        str(OUTPUT_DIR / "layout_preview.step")).solids().vals()
    panel_preview = cq.Compound.makeCompound(
        [solid.translate((0, 0, PANEL_DECK_CAD_Z)) for solid in preview_solids])
    assembly.add(panel_preview, name="panel_arm_and_electronics")
    add_ramp_to_assembly(assembly, cq, panel, ramp)
    output_path = OUTPUT_DIR / "rover_ramp_panel_preview.step"
    assembly.export(str(output_path))
    print(f"Combined rover, cover and ramp preview written to {output_path}")


def write_combined_laser_sheet(cq, panel, rocker_camera):
    import ezdxf
    from ezdxf import bbox

    namespace = "http://www.w3.org/2000/svg"
    ET.register_namespace("", namespace)
    sources = []
    for filename in ("laser_sheet.svg", "ramp_cutting_template.svg"):
        root = ET.parse(OUTPUT_DIR / filename).getroot()
        view_box = [float(value) for value in root.get("viewBox", "").split()]
        if (len(view_box) != 4 or view_box[:2] != [0.0, 0.0]
                or root.get("width") != f"{view_box[2]}mm"
                or root.get("height") != f"{view_box[3]}mm"):
            raise ValueError(f"Expected a millimetre SVG with a matching viewBox: {filename}")
        if any(element.tag.split("}")[-1] not in {"svg", "g", "path", "circle", "rect", "polygon"}
               for element in root.iter()):
            raise ValueError(f"Unexpected non-cut element in {filename}")
        sources.append((root, view_box[2], view_box[3]))

    (panel_svg, panel_width, panel_height), (ramp_svg, ramp_width, ramp_height) = sources
    for group in ramp_svg:
        if group.tag.split("}")[-1] != "g" or len(group) == 0:
            raise ValueError("Unexpected ramp cutting layout")
        outline = group[0]
        group.remove(outline)
        group.append(outline)
    sheet = ET.Element(f"{{{namespace}}}svg")
    for name, source, x in (("panel", panel_svg, 0), ("ramp", ramp_svg, panel_width)):
        group = ET.SubElement(sheet, "g", {"data-source": name, "transform": f"translate({x} 0)"})
        group.extend(list(source))

    camera_parts = (("camera_base", rocker_camera.horizontal_plate(False)),
                    ("camera_side", rocker_camera.tabbed_wall(60, 100, rocker_camera.TAB_POSITIONS)),
                    ("camera_side", rocker_camera.tabbed_wall(60, 100, rocker_camera.TAB_POSITIONS)),
                    ("camera_back", rocker_camera.tabbed_wall(55, 100, rocker_camera.BACK_TAB_POSITIONS)),
                    ("camera_top", rocker_camera.horizontal_plate(True)))
    camera_x = panel_width + 10.0
    camera_y = ramp_height + 10.0
    camera_height = 0.0
    with TemporaryDirectory() as temp_dir:
        for index, (name, part) in enumerate(camera_parts):
            dxf_path = Path(temp_dir) / f"{index}.dxf"
            cq.exporters.export(part.faces(">Z"), str(dxf_path))
            bounds = bbox.extents(ezdxf.readfile(dxf_path).modelspace())
            panel.append_dxf_to_sheet(sheet, dxf_path, name, camera_x, camera_y)
            camera_x += bounds.size.x + 10.0
            camera_height = max(camera_height, bounds.size.y)

    width = max(panel_width + ramp_width, camera_x)
    height = max(panel_height, camera_y + camera_height + 10.0)
    sheet.set("width", f"{width}mm")
    sheet.set("height", f"{height}mm")
    sheet.set("viewBox", f"0 0 {width} {height}")
    output_path = OUTPUT_DIR / "combined_laser_sheet.svg"
    ET.ElementTree(sheet).write(output_path, encoding="utf-8", xml_declaration=True)
    print(f"Combined cutting sheet written to {output_path} ({width:.1f} x {height:.1f} mm)")


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--rover-step', type=Path)
    parser.add_argument('--g20-step', type=Path)
    parser.add_argument('--rocker-step', type=Path)
    args = parser.parse_args(argv)
    import cadquery as cq
    if __package__:
        from .generators import panel, ramp, rocker_camera
    else:
        from generators import panel, ramp, rocker_camera

    panel.main(rover_step=args.rover_step, g20_step=args.g20_step)
    ramp.main(OUTPUT_DIR)
    rocker_camera.main(rocker_step=args.rocker_step)
    write_combined_laser_sheet(cq, panel, rocker_camera)
    write_ramp_panel_preview(cq, panel, ramp)
    if args.rover_step:
        write_combined_preview(cq, panel, ramp, args.rover_step)


if __name__ == "__main__":
    main()