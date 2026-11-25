from pathlib import Path
import math
from xml.etree.ElementTree import Element, ElementTree, SubElement

import cadquery as cq
import ezdxf
from ezdxf import bbox, edgeminer, edgesmith
from matplotlib import pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Arc, Circle, Rectangle


PANEL_DIR = Path(__file__).resolve().parents[1]
DESIGN_ROOT = PANEL_DIR.parent
OUTPUT_DIR = PANEL_DIR / "rover_panel_design"
THICKNESS = 3.0
DECK_WIDTH = 190.0
FRONT = -134.36
REAR = 185.64
TONGUE_WIDTH = 60.0
TONGUE_LENGTH = 3.0
NUC_SIDE_X = 60.5
NUC_BACK_Y = 143.8
JOINT_SLOT_WIDTH = 2.8
JOINT_SLOT_LENGTH = 17.8
KERF_PER_SIDE = 0.15

MOUNT_HOLES = [(-80.0, -107.84), (80.0, -107.84),
               (-82.0, 148.30), (82.0, 148.30),
               (-74.0, 9.64), (74.0, 9.64)]
HEAD_CLEARANCES = [(-30.0, -123.16), (30.0, -123.16),
                   (-74.0, -40.36), (74.0, -40.36),
                   (-14.0, 18.64), (14.0, 18.64),
                   (-52.0, 169.64), (52.0, 169.64)]
FITTING_OPENINGS = [(-56.0, 6.85), (56.0, 6.85)]
OTHER_CLEARANCES = [(-84.7, 18.64, 7.5), (-33.7, 18.64, 7.5),
                    (33.7, 18.64, 7.5), (84.7, 18.64, 7.5),
                    (-32.7, 157.64, 7.5), (32.7, 157.64, 7.5),
                    (-19.7, 157.64, 4.0), (19.7, 157.64, 4.0)]
NUC_CENTER_Y = 85.5
NUC_FRONT_STOP_Y = 27.5
SIDE_TAB_Y = (49.5, 85.5, 130.0)
NUC_ROOF_HEIGHT = 48.0
NUC_WALL_HEIGHT = 66.0
NUC_LEDGE_HEIGHT = 8.0
LIDAR_BOLT_RADIUS = 29.5
G20_X = 0.0
G20_Y = -61.5
LASER_SHEET_WIDTH = 350.0
LASER_SHEET_HEIGHT = 448.0
LASER_LAYOUT = [
    ("bottom", 10.0, 10.0),
    ("nuc_side_cut_two", 210.0, 10.0),
    ("nuc_side_cut_two", 210.0, 89.0),
    ("nuc_front", 210.0, 168.0),
    ("nuc_back", 210.0, 247.0),
    ("nuc_roof", 210.0, 326.0),
    ("nuc_ledge_cut_three", 10.0, 347.0),
    ("nuc_ledge_cut_three", 10.0, 365.0),
    ("nuc_ledge_cut_three", 10.0, 383.0),
]


def make_panel(tongue, cut_paths=True, front=FRONT):
    half_width = DECK_WIDTH / 2
    points = [(-half_width, front)]
    if tongue:
        points.extend([(-TONGUE_WIDTH / 2, front),
                       (-TONGUE_WIDTH / 2, front - TONGUE_LENGTH),
                       (TONGUE_WIDTH / 2, front - TONGUE_LENGTH),
                       (TONGUE_WIDTH / 2, front)])
    points.extend([(half_width, front), (half_width, REAR),
                   (-half_width, REAR)])
    panel = cq.Workplane("XY").polyline(points).close().extrude(THICKNESS)
    for x, y in MOUNT_HOLES:
        cutter = cq.Workplane("XY").center(x, y).circle(2.4).extrude(THICKNESS)
        panel = panel.cut(cutter)
    for x, y in HEAD_CLEARANCES:
        cutter = cq.Workplane("XY").center(x, y).circle(6.5).extrude(THICKNESS)
        panel = panel.cut(cutter)
    for x, y in FITTING_OPENINGS:
        cutter = cq.Workplane("XY").center(x, y).circle(12.0).extrude(THICKNESS)
        panel = panel.cut(cutter)
    for x, y, radius in OTHER_CLEARANCES:
        cutter = cq.Workplane("XY").center(x, y).circle(radius).extrude(THICKNESS)
        panel = panel.cut(cutter)
    adjustment = 0.0 if cut_paths else 2 * KERF_PER_SIDE
    for x in (-50.0, 50.0):
        cutter = (cq.Workplane("XY").center(x, NUC_FRONT_STOP_Y)
                  .rect(11.8 + adjustment, JOINT_SLOT_WIDTH + adjustment)
                  .extrude(THICKNESS))
        panel = panel.cut(cutter)
    for x in (-NUC_SIDE_X, NUC_SIDE_X):
        for y in SIDE_TAB_Y:
            cutter = (cq.Workplane("XY").center(x, y)
                      .rect(JOINT_SLOT_WIDTH + adjustment, JOINT_SLOT_LENGTH + adjustment)
                      .extrude(THICKNESS))
            panel = panel.cut(cutter)
    for x in (-13.0, 13.0):
        adjustment = 0.0 if cut_paths else 2 * KERF_PER_SIDE
        cutter = (cq.Workplane("XY").center(x, NUC_BACK_Y)
                  .rect(JOINT_SLOT_LENGTH + adjustment, JOINT_SLOT_WIDTH + adjustment)
                  .extrude(THICKNESS))
        panel = panel.cut(cutter)
    return panel


def make_nuc_wall(width, bottom_tabs, window_width):
    points = [(-width / 2, 0)]
    for position, length in bottom_tabs:
        points.extend([(position - length / 2, 0),
                       (position - length / 2, -THICKNESS),
                       (position + length / 2, -THICKNESS),
                       (position + length / 2, 0)])
    points.extend([(width / 2, 0), (width / 2, NUC_WALL_HEIGHT),
                   (-width / 2, NUC_WALL_HEIGHT)])
    wall = cq.Workplane("XY").polyline(points).close().extrude(THICKNESS)
    wall = wall.cut(cq.Workplane("XY").center(0, 22).rect(window_width, 30).extrude(THICKNESS))
    return wall


def make_nuc_side():
    center_y = (NUC_FRONT_STOP_Y + NUC_BACK_Y) / 2
    bottom_tabs = [(y - center_y, 18.0) for y in SIDE_TAB_Y]
    wall = make_nuc_wall(NUC_BACK_Y - NUC_FRONT_STOP_Y, bottom_tabs, 96.0)
    for y in (NUC_FRONT_STOP_Y + 7.0, 49.0, 122.0):
        tie = cq.Workplane("XY").center(y - center_y, 58).rect(6, 4).extrude(THICKNESS)
        wall = wall.cut(tie)
    for position in (-30.0, 30.0):
        bolt = cq.Workplane("XY").center(position, 44).circle(1.7).extrude(THICKNESS)
        wall = wall.cut(bolt)
    return wall


def make_nuc_end(front):
    bottom_tabs = [(x, 12.0 if front else 18.0)
                   for x in ((-50.0, 50.0) if front else (-13.0, 13.0))]
    wall = make_nuc_wall(118.0, bottom_tabs, 100.0)
    if front:
        for x in (-53.0, 53.0):
            tie = cq.Workplane("XY").center(x, 58).rect(6, 4).extrude(THICKNESS)
            wall = wall.cut(tie)
    else:
        for x in (-30.0, 30.0):
            bolt = cq.Workplane("XY").center(x, 44).circle(1.7).extrude(THICKNESS)
            wall = wall.cut(bolt)
    for x in (-35.0, 35.0):
        tie = cq.Workplane("XY").center(x, 58).rect(6, 4).extrude(THICKNESS)
        wall = wall.cut(tie)
    return wall


def make_nuc_roof(cut_paths=True):
    center_y = (NUC_FRONT_STOP_Y + NUC_BACK_Y) / 2
    roof = cq.Workplane("XY").center(0, center_y).rect(117, 112).extrude(THICKNESS)
    for x in (-35.0, 35.0):
        for y in (49.0, 59.0, 112.0, 122.0):
            roof = roof.cut(cq.Workplane("XY").center(x, y).rect(6, 3).extrude(THICKNESS))
    offset = LIDAR_BOLT_RADIUS / math.sqrt(2)
    radius = 1.55 if cut_paths else 1.55 + KERF_PER_SIDE
    for x in (-offset, offset):
        for y in (center_y - offset, center_y + offset):
            roof = roof.cut(cq.Workplane("XY").center(x, y).circle(radius).extrude(THICKNESS))
    return roof


def make_nuc_ledge():
    ledge = cq.Workplane("XY").rect(90, NUC_LEDGE_HEIGHT).extrude(THICKNESS)
    for position in (-30.0, 30.0):
        bolt = cq.Workplane("XY").center(position, 0).circle(1.7).extrude(THICKNESS)
        ledge = ledge.cut(bolt)
    return ledge


def nuc_assembly_parts():
    center_y = (NUC_FRONT_STOP_Y + NUC_BACK_Y) / 2
    side = make_nuc_side().val()
    parts = {"bottom": make_panel(tongue=True, cut_paths=False).val()}
    for name, x in (("nuc_left", -NUC_SIDE_X), ("nuc_right", NUC_SIDE_X)):
        parts[name] = (side.rotate((0, 0, 0), (1, 0, 0), 90)
                       .rotate((0, 0, 0), (0, 0, 1), 90)
                       .translate((x - THICKNESS / 2, center_y, THICKNESS)))
    for name, y, front in (("nuc_front", NUC_FRONT_STOP_Y, True),
                            ("nuc_back", NUC_BACK_Y, False)):
        parts[name] = (make_nuc_end(front).val()
                       .rotate((0, 0, 0), (1, 0, 0), 90)
                       .translate((0, y + THICKNESS / 2, THICKNESS)))
    ledge = make_nuc_ledge().val()
    for name, x in (("ledge_left", -57.5), ("ledge_right", 57.5)):
        parts[name] = (ledge.rotate((0, 0, 0), (1, 0, 0), 90)
                       .rotate((0, 0, 0), (0, 0, 1), 90)
                       .translate((x - THICKNESS / 2, center_y,
                                   THICKNESS + NUC_ROOF_HEIGHT - NUC_LEDGE_HEIGHT / 2)))
    parts["ledge_back"] = (ledge.rotate((0, 0, 0), (1, 0, 0), 90)
                           .translate((0, NUC_BACK_Y - THICKNESS / 2,
                                       THICKNESS + NUC_ROOF_HEIGHT - NUC_LEDGE_HEIGHT / 2)))
    parts["nuc_roof"] = make_nuc_roof(cut_paths=False).val().translate(
        (0, 0, THICKNESS + NUC_ROOF_HEIGHT))
    return parts


def place_g20_base():
    base_path = DESIGN_ROOT / "cad" / "G20_base.STEP"
    return (cq.importers.importStep(str(base_path))
            .val().rotate((0, 0, 0), (1, 0, 0), 90)
            .translate((G20_X, G20_Y, THICKNESS + 16)))


def draw_dxf_entities(ax, entities):
    for entity in entities:
        if entity.dxftype() == "LINE":
            ax.plot([entity.dxf.start.x, entity.dxf.end.x],
                    [entity.dxf.start.y, entity.dxf.end.y], color="black", linewidth=0.5)
        elif entity.dxftype() == "CIRCLE":
            center = (entity.dxf.center.x, entity.dxf.center.y)
            ax.add_patch(Circle(center, entity.dxf.radius, fill=False, color="black", linewidth=0.5))
        elif entity.dxftype() == "ARC":
            center = (entity.dxf.center.x, entity.dxf.center.y)
            ax.add_patch(Arc(center, 2 * entity.dxf.radius, 2 * entity.dxf.radius,
                             theta1=entity.dxf.start_angle, theta2=entity.dxf.end_angle,
                             color="black", linewidth=0.5))
        else:
            raise ValueError(f"Unsupported DXF entity: {entity.dxftype()}")


def write_mounting_guide():
    rover_path = (DESIGN_ROOT / "cad" / "RoverCadFiles" / "CAD files" /
                  "Leo Rover v1.9 v5.step")
    solids = cq.importers.importStep(str(rover_path)).solids().vals()
    fig, ax = plt.subplots(figsize=(8, 12))
    for index in (35, 220, 507, 520):
        top_faces = [face for face in solids[index].Faces()
                     if face.geomType() == "PLANE" and face.Area() > 100
                     and face.BoundingBox().zlen < 0.01 and face.BoundingBox().zmax > 19]
        for face in top_faces:
            for edge in face.outerWire().Edges():
                vertices, _ = edge.sample(30)
                ax.plot([point.x for point in vertices], [point.y for point in vertices],
                        color="#168b69", linestyle="--", linewidth=1)
    entities = list(ezdxf.readfile(OUTPUT_DIR / "bottom.dxf").modelspace())
    draw_dxf_entities(ax, entities)
    arm_bounds = place_g20_base().BoundingBox()
    ax.add_patch(Rectangle((arm_bounds.xmin, arm_bounds.ymin), arm_bounds.xlen,
                           arm_bounds.ylen, fill=False, edgecolor="#aa6500",
                           linestyle=":", linewidth=1.5))
    retained = HEAD_CLEARANCES + [(x, y) for x, y, radius in OTHER_CLEARANCES if radius == 7.5]
    for number, (x, y) in enumerate(retained, 1):
        ax.add_patch(Circle((x, y), 3.2, color="#c0392b"))
        ax.annotate(str(number), (x, y), xytext=(3, 5), textcoords="offset points", fontsize=7)
    for number, (x, y) in enumerate(MOUNT_HOLES, len(retained) + 1):
        ax.add_patch(Circle((x, y), 3.2, color="#1263a5"))
        ax.annotate(str(number), (x, y), xytext=(3, 5), textcoords="offset points", fontsize=7)
    ax.set_aspect("equal")
    ax.set_xlim(-105, 105)
    ax.set_ylim(FRONT - TONGUE_LENGTH - 12, REAR + 15)
    ax.set_xlabel("Across rover (mm)")
    ax.set_ylabel("Front below, rear above (mm)")
    ax.set_title("Lower panel and rover deck: screw positions")
    ax.legend(handles=[
        Line2D([0], [0], color="black", label="Lower panel cut paths"),
        Line2D([0], [0], color="#168b69", linestyle="--", label="Rover deck edges (CAD)"),
        Line2D([0], [0], color="#aa6500", linestyle=":", label="G20 base bounding box"),
        Line2D([0], [0], marker="o", color="#c0392b", linestyle="none",
               label="1-14: existing screws; 3 and 4 need panel removal"),
        Line2D([0], [0], marker="o", color="#1263a5", linestyle="none",
               label="15-20: remove and replace with longer mounting screws"),
    ], loc="upper center", bbox_to_anchor=(0.5, -0.07), fontsize=8)
    fig.savefig(OUTPUT_DIR / "mounting_guide.png", dpi=180, bbox_inches="tight")
    plt.close(fig)


def write_mockup_pdf(parts):
    page_width, page_height = 210.0, 297.0
    area_width, area_height, overlap = 190.0, 262.0, 10.0
    step_x, step_y = area_width - overlap, area_height - overlap
    with PdfPages(OUTPUT_DIR / "mockup_a4.pdf") as pdf:
        for name, quantity in parts:
            entities = list(ezdxf.readfile(OUTPUT_DIR / f"{name}.dxf").modelspace())
            bounds = bbox.extents(entities)
            count_x = max(1, math.ceil((bounds.size.x - overlap) / step_x))
            count_y = max(1, math.ceil((bounds.size.y - overlap) / step_y))
            for row in range(count_y):
                for column in range(count_x):
                    fig = plt.figure(figsize=(page_width / 25.4, page_height / 25.4))
                    ax = fig.add_axes([10 / page_width, 15 / page_height,
                                       area_width / page_width, area_height / page_height])
                    x_min = bounds.extmin.x + column * step_x
                    y_min = bounds.extmin.y + row * step_y
                    ax.set_xlim(x_min, x_min + area_width)
                    ax.set_ylim(y_min, y_min + area_height)
                    ax.set_aspect("equal")
                    ax.set_axis_off()
                    draw_dxf_entities(ax, entities)
                    if row < count_y - 1:
                        ax.axhline(y_min + step_y, color="blue", linestyle="--", linewidth=0.4)
                    if row > 0:
                        ax.axhline(y_min + overlap, color="blue", linestyle="--", linewidth=0.4)
                    if column < count_x - 1:
                        ax.axvline(x_min + step_x, color="blue", linestyle="--", linewidth=0.4)
                    if column > 0:
                        ax.axvline(x_min + overlap, color="blue", linestyle="--", linewidth=0.4)
                    title = f"{name} | cut {quantity} | tile {column + 1},{row + 1} of {count_x},{count_y}"
                    fig.text(10 / page_width, 287 / page_height, title, fontsize=8)
                    fig.text(10 / page_width, 10 / page_height,
                             "Print at 100%; blue dashed lines mark the 10 mm overlap.", fontsize=7)
                    fig.add_artist(Line2D([10 / page_width, 60 / page_width],
                                          [5 / page_height, 5 / page_height],
                                          transform=fig.transFigure, color="black", linewidth=1))
                    fig.text(62 / page_width, 4 / page_height, "50 mm", fontsize=7)
                    pdf.savefig(fig)
                    plt.close(fig)


def append_dxf_to_sheet(sheet, dxf_path, name, x, y):
    entities = list(ezdxf.readfile(dxf_path).modelspace())
    bounds = bbox.extents(entities)
    group = SubElement(sheet, "g", {
        "data-part": name,
        "transform": f"translate({x - bounds.extmin.x:.6f} {y + bounds.extmax.y:.6f}) scale(1 -1)",
        "fill": "none", "stroke": "#ff0000", "stroke-width": "0.1",
    })
    unsupported = {entity.dxftype() for entity in entities} - {"LINE", "CIRCLE"}
    if unsupported:
        raise ValueError(f"Unsupported laser sheet entities: {sorted(unsupported)}")
    lines = [entity for entity in entities if entity.dxftype() == "LINE"]
    edges = list(edgesmith.edges_from_entities_2d(lines))
    chains = edgeminer.find_all_simple_chains(edgeminer.Deposit(edges))
    if sum(len(chain) for chain in chains) != len(lines):
        raise ValueError(f"Missing contour segments in {name}")
    for entity in entities:
        if entity.dxftype() == "CIRCLE":
            SubElement(group, "circle", {
                "cx": f"{entity.dxf.center.x:.6f}",
                "cy": f"{entity.dxf.center.y:.6f}",
                "r": f"{entity.dxf.radius:.6f}",
            })
    for chain in sorted(chains, key=lambda chain: abs(edgesmith.loop_area(chain))):
        if not edgeminer.is_loop(chain):
            raise ValueError(f"Open contour in {name}")
        points = [chain[0].start, *(edge.end for edge in chain)]
        path = f"M {points[0].x:.6f} {points[0].y:.6f} "
        path += " ".join(f"L {point.x:.6f} {point.y:.6f}" for point in points[1:])
        SubElement(group, "path", {"d": path + " Z"})


def write_laser_sheet():
    sheet = Element("svg", {
        "xmlns": "http://www.w3.org/2000/svg",
        "width": f"{LASER_SHEET_WIDTH}mm",
        "height": f"{LASER_SHEET_HEIGHT}mm",
        "viewBox": f"0 0 {LASER_SHEET_WIDTH} {LASER_SHEET_HEIGHT}",
    })
    for name, x, y in LASER_LAYOUT:
        append_dxf_to_sheet(sheet, OUTPUT_DIR / f"{name}.dxf", name, x, y)
    ElementTree(sheet).write(OUTPUT_DIR / "laser_sheet.svg", encoding="utf-8", xml_declaration=True)


def main():
    OUTPUT_DIR.mkdir(exist_ok=True)
    bottom = make_panel(tongue=True)
    cut_parts = (("bottom", bottom, 1),
                 ("nuc_side_cut_two", make_nuc_side(), 2),
                 ("nuc_front", make_nuc_end(True), 1),
                 ("nuc_back", make_nuc_end(False), 1),
                 ("nuc_roof", make_nuc_roof(), 1),
                 ("nuc_ledge_cut_three", make_nuc_ledge(), 3))
    for name, part, quantity in cut_parts:
        cq.exporters.export(part.faces(">Z"), str(OUTPUT_DIR / f"{name}.dxf"))
    write_laser_sheet()
    write_mockup_pdf([(name, quantity) for name, _, quantity in cut_parts])
    write_mounting_guide()
    assembly = cq.Assembly(name="rover_panel")
    for name, part in nuc_assembly_parts().items():
        assembly.add(part, name=name)
    assembly.export(str(OUTPUT_DIR / "panel.step"))

    arm = place_g20_base()
    nuc = (cq.Workplane("XY").box(117, 112, 36.8, centered=(True, True, False))
            .translate((0, NUC_CENTER_Y, THICKNESS)).val())
    assembly.add(arm, name="g20_base_reference")
    assembly.add(nuc, name="nuc_envelope_reference")
    assembly.export(str(OUTPUT_DIR / "layout_preview.step"))
    print(f"Fit-check files written to {OUTPUT_DIR}")


if __name__ == "__main__":
    main()