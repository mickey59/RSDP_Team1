import math
from pathlib import Path
from xml.etree.ElementTree import Element, SubElement, ElementTree

# ============================================================
# PARAMETERS (millimetres)
# ============================================================

BASE_WIDTH = 80.0

# Collection floor: a level section at the mouth, top at world height
# 280 mm (the block is swept in here).
FLAT_LENGTH = 150.0
COLLECTION_HEIGHT = 280.0

# Drop-off edge at the deposit end, at world height 310 mm.
DEPOSIT_HEIGHT = 310.0
RISE = DEPOSIT_HEIGHT - COLLECTION_HEIGHT

# Side walls rise this far above the local floor surface, so their tops
# are at 290 mm at the mouth and 320 mm at the deposit end.
WALL_TOP = 10.0

# Wall material below the floor surface (slot clearance + meat).
SKIRT = 8.0

# Keep the slope gentle so the block is easy to push up.
MAX_RAMP_ANGLE = 7.0          # degrees

WOOD_THICKNESS = 3.0

# Finger dimensions measured along each joint edge
FINGER_WIDTH = 14.0
FINGER_PITCH = 28.0
EDGE_MARGIN = 20.0

# Slot dimensions account for the laser kerf.
# Measure the kerf of your machine with a test cut.
KERF = 0.15
FIT_CLEARANCE = 0.10
LASER_SOFTWARE_COMPENSATES_KERF = False

# The rover cover deck height is used to align its tongue with a ramp side wall.
ROVER_DECK_HEIGHT = 303.0
TONGUE_WIDTH = 60.0        # must be < RAMP_WIDTH to pass between walls

# End apron at the deposit (rover) end: a flat vertical wall from
# APRON_BOTTOM up to the deposit edge, glued between the side walls.
APRON_BOTTOM = 280.0

# A4 paper mock-up settings (portrait pages).
PAGE_MARGIN = 10.0   # printer-safe margin around each page
PIECE_GAP = 6.0      # gap between pieces when packing a page

# ============================================================
# DERIVED DIMENSIONS
# ============================================================

# The ramp starts where the flat collection floor ends and climbs RISE
# over a horizontal run set by the maximum allowed slope angle.
RAMP_RUN = RISE / math.tan(math.radians(MAX_RAMP_ANGLE))
RAMP_LENGTH = math.hypot(RAMP_RUN, RISE)
RAMP_ANGLE = math.atan2(RISE, RAMP_RUN)
TOTAL_LENGTH = FLAT_LENGTH + RAMP_RUN

# The flat base plate extends beyond the low end to support the stop slot.
JUNCTION_MEAT = 6.0
SLOPE_JUNCTION_GAP = 2.5
RAMP_LOWER_EXTENSION = 1.0
BASE_LENGTH = FLAT_LENGTH + JUNCTION_MEAT - SLOPE_JUNCTION_GAP

# Side walls are centred one material thickness in from each base edge.
# This leaves a 71 mm gap between their inside faces for 3 mm material.
SIDE_WALL_CENTRES = (WOOD_THICKNESS, BASE_WIDTH - WOOD_THICKNESS)
RAMP_WIDTH = BASE_WIDTH - 3 * WOOD_THICKNESS

TAB_DEPTH = WOOD_THICKNESS

APRON_HEIGHT = DEPOSIT_HEIGHT - APRON_BOTTOM

def slot_dimension(tab_dimension):
    """SVG slot dimension allowing for kerf and desired physical clearance."""
    if LASER_SOFTWARE_COMPENSATES_KERF:
        return tab_dimension + FIT_CLEARANCE
    return tab_dimension - 2 * KERF + FIT_CLEARANCE

SLOT_THICKNESS = slot_dimension(WOOD_THICKNESS)

# ============================================================
# DRAWING INFRASTRUCTURE
#
# Every part is built as a list of shapes in its own local
# coordinate system.  Shape tuples:
#   ("poly",  [(x, y), ...])                  cut outline
#   ("rect",  x, y, width, height)            rectangular slot
#   ("rrect", cx, cy, length, width, angle)   rotated slot
#   ("line",  x1, y1, x2, y2)                 guide line (A4 pages only)
# ============================================================

CUT_STYLE = {
    "fill": "none",
    "stroke": "#FF0000",
    "stroke-width": "0.1"
}
GUIDE_STYLE = {
    "fill": "none",
    "stroke": "#0066CC",
    "stroke-width": "0.2",
    "stroke-dasharray": "3,2"
}
TEXT_STYLE = {
    "fill": "#0066CC",
    "font-size": "3",
    "font-family": "sans-serif"
}
FRAME_STYLE = {
    "fill": "none",
    "stroke": "#999999",
    "stroke-width": "0.2",
    "stroke-dasharray": "4,3"
}


class Part:
    """One physical piece: a name plus shapes in local coordinates."""

    def __init__(self, name):
        self.name = name
        self.shapes = []

    def polygon(self, points):
        self.shapes.append(("poly", [(float(x), float(y)) for x, y in points]))

    def rect(self, x, y, width, height):
        self.shapes.append(
            ("rect", float(x), float(y), float(width), float(height))
        )

    def rotated_rect(self, cx, cy, length, width, angle_degrees):
        self.shapes.append(
            ("rrect", float(cx), float(cy), float(length),
             float(width), float(angle_degrees))
        )

    def guide_line(self, x1, y1, x2, y2):
        self.shapes.append(
            ("line", float(x1), float(y1), float(x2), float(y2))
        )


# ------------------------------------------------------------
# Shape transforms and measurements
# ------------------------------------------------------------

def rrect_corners(cx, cy, length, width, angle_degrees):
    """Corner points of a rotated rectangle (SVG rotate() convention)."""
    angle = math.radians(angle_degrees)
    ca, sa = math.cos(angle), math.sin(angle)
    return [
        (cx + dx * ca - dy * sa, cy + dx * sa + dy * ca)
        for dx, dy in ((-length / 2, -width / 2), (length / 2, -width / 2),
                       (length / 2, width / 2), (-length / 2, width / 2))
    ]


def shape_bounds(shapes):
    xs, ys = [], []
    for shape in shapes:
        if shape[0] == "poly":
            for x, y in shape[1]:
                xs.append(x)
                ys.append(y)
        elif shape[0] == "rect":
            _, x, y, w, h = shape
            xs += (x, x + w)
            ys += (y, y + h)
        elif shape[0] == "rrect":
            for px, py in rrect_corners(*shape[1:]):
                xs.append(px)
                ys.append(py)
        elif shape[0] == "line":
            _, x1, y1, x2, y2 = shape
            xs += (x1, x2)
            ys += (y1, y2)
    return min(xs), min(ys), max(xs), max(ys)


def translate_shapes(shapes, dx, dy):
    moved = []
    for shape in shapes:
        if shape[0] == "poly":
            moved.append(("poly", [(x + dx, y + dy) for x, y in shape[1]]))
        elif shape[0] == "rect":
            _, x, y, w, h = shape
            moved.append(("rect", x + dx, y + dy, w, h))
        elif shape[0] == "rrect":
            _, cx, cy, length, width, angle = shape
            moved.append(("rrect", cx + dx, cy + dy, length, width, angle))
        elif shape[0] == "line":
            _, x1, y1, x2, y2 = shape
            moved.append(("line", x1 + dx, y1 + dy, x2 + dx, y2 + dy))
    return moved


def normalize_shapes(shapes):
    """Shift shapes so their bounding box starts at (0, 0)."""
    x0, y0, x1, y1 = shape_bounds(shapes)
    return translate_shapes(shapes, -x0, -y0), x1 - x0, y1 - y0


def rotated90_shapes(shapes):
    """Rotate shapes 90 degrees: (x, y) -> (-y, x), i.e. SVG rotate(90)."""
    turned = []
    for shape in shapes:
        if shape[0] == "poly":
            turned.append(("poly", [(-y, x) for x, y in shape[1]]))
        elif shape[0] == "rect":
            _, x, y, w, h = shape
            turned.append(("rect", -(y + h), x, h, w))
        elif shape[0] == "rrect":
            _, cx, cy, length, width, angle = shape
            turned.append(("rrect", -cy, cx, length, width, angle + 90.0))
        elif shape[0] == "line":
            _, x1, y1, x2, y2 = shape
            turned.append(("line", -y1, x1, -y2, x2))
    return turned


# ------------------------------------------------------------
# Splitting long parts so they fit on A4 paper
# ------------------------------------------------------------

def clip_polygon_x(points, cut, keep_left):
    """Sutherland-Hodgman clip against x <= cut (or x >= cut)."""
    result = []
    for i in range(len(points)):
        px, py = points[i - 1]
        qx, qy = points[i]
        p_inside = (px <= cut) == keep_left
        q_inside = (qx <= cut) == keep_left
        if p_inside != q_inside:
            t = (cut - px) / (qx - px)
            result.append((cut, py + t * (qy - py)))
        if q_inside:
            result.append((qx, qy))
    return result


def clip_shapes_x(shapes, cut, keep_left):
    clipped = []
    for shape in shapes:
        if shape[0] == "poly":
            points = clip_polygon_x(shape[1], cut, keep_left)
            if len(points) >= 3:
                clipped.append(("poly", points))
        elif shape[0] == "rect":
            _, x, y, w, h = shape
            if keep_left:
                right = min(x + w, cut)
                if right - x > 1e-6:
                    clipped.append(("rect", x, y, right - x, h))
            else:
                left = max(x, cut)
                if x + w - left > 1e-6:
                    clipped.append(("rect", left, y, x + w - left, h))
        elif shape[0] == "rrect":
            points = clip_polygon_x(rrect_corners(*shape[1:]), cut, keep_left)
            if len(points) >= 3:
                clipped.append(("poly", points))
        elif shape[0] == "line":
            _, x1, y1, x2, y2 = shape
            in1 = (x1 <= cut) == keep_left
            in2 = (x2 <= cut) == keep_left
            if in1 and in2:
                clipped.append(shape)
            elif in1 != in2 and x1 != x2:
                t = (cut - x1) / (x2 - x1)
                cross_y = y1 + t * (y2 - y1)
                if in1:
                    clipped.append(("line", x1, y1, cut, cross_y))
                else:
                    clipped.append(("line", cut, cross_y, x2, y2))
    return clipped


def choose_split(shapes, x0, x1):
    """Split position near the middle that avoids slicing through slots."""
    mid = (x0 + x1) / 2
    slots = []
    for shape in shapes:
        if shape[0] == "rect":
            _, sx, _, sw, _ = shape
            interval = (sx, sx + sw)
        elif shape[0] == "rrect":
            _, cx, _, length, _, _ = shape
            interval = (cx - length / 2, cx + length / 2)
        else:
            continue
        # Ignore the part's own full-width outline rectangle.
        if interval[0] < x0 + 2.0 or interval[1] > x1 - 2.0:
            continue
        slots.append(interval)
    for offset in range(61):
        for cut in (mid + offset, mid - offset):
            if not x0 + 30.0 <= cut <= x1 - 30.0:
                continue
            if all(cut <= a - 1.0 or cut >= b + 1.0 for a, b in slots):
                return cut
    return mid


def split_part(part):
    """Split a part in two at a vertical line; mark the seam edges."""
    x0, _, x1, _ = shape_bounds(part.shapes)
    cut = choose_split(part.shapes, x0, x1)
    pieces = []
    for keep_left, seam_on_right in ((True, True), (False, False)):
        piece = Part(part.name)
        piece.shapes = clip_shapes_x(part.shapes, cut, keep_left)
        piece.shapes, w, h = normalize_shapes(piece.shapes)
        seam_x = w if seam_on_right else 0.0
        piece.guide_line(seam_x, 0.0, seam_x, h)
        pieces.append(piece)
    return pieces


def pieces_that_fit(part, max_w, max_h):
    """Recursively split a part until every piece fits the printable area."""
    part.shapes, w, h = normalize_shapes(part.shapes)
    if (w <= max_w and h <= max_h) or (h <= max_w and w <= max_h):
        return [part]
    left, right = split_part(part)
    return (pieces_that_fit(left, max_w, max_h)
            + pieces_that_fit(right, max_w, max_h))


# ------------------------------------------------------------
# Packing pieces onto A4 pages
# ------------------------------------------------------------

PAGE_W, PAGE_H = 210.0, 297.0
USABLE_W = PAGE_W - 2 * PAGE_MARGIN
USABLE_H = PAGE_H - 2 * PAGE_MARGIN


def place_piece(piece, placements, free_rects):
    """Best-area-fit placement into one page's free rectangles."""
    name, shapes, w, h = piece
    best = None
    for fi, (fx, fy, fw, fh) in enumerate(free_rects):
        for rotate in (False, True):
            pw, ph = (h, w) if rotate else (w, h)
            if pw <= fw + 1e-9 and ph <= fh + 1e-9:
                score = fw * fh - pw * ph
                if best is None or score < best[0]:
                    best = (score, fi, rotate)
    if best is None:
        return False

    _, fi, rotate = best
    fx, fy, fw, fh = free_rects.pop(fi)
    if rotate:
        shapes = rotated90_shapes(shapes)
    shapes, w, h = normalize_shapes(shapes)
    placements.append((name, shapes, w, h, fx, fy))

    # Guillotine split; right and below stay disjoint from other free rects.
    right = (fx + w + PIECE_GAP, fy, fw - w - PIECE_GAP, h)
    below = (fx, fy + h + PIECE_GAP, fw, fh - h - PIECE_GAP)
    for free in (right, below):
        if free[2] > 1.0 and free[3] > 1.0:
            free_rects.append(free)
    return True


def pack_pieces(pieces):
    """Pack pieces biggest-first, starting a fresh A4 page when needed."""
    pages = []
    placements = []
    free_rects = [(0.0, 0.0, USABLE_W, USABLE_H)]
    biggest_first = sorted(pieces, key=lambda p: max(p[2], p[3]),
                           reverse=True)
    for piece in biggest_first:
        if place_piece(piece, placements, free_rects):
            continue
        if placements:
            pages.append(placements)
        placements = []
        free_rects = [(0.0, 0.0, USABLE_W, USABLE_H)]
        if not place_piece(piece, placements, free_rects):
            raise ValueError(f"{piece[0]} is too big for an A4 page")
    if placements:
        pages.append(placements)
    return pages


# ------------------------------------------------------------
# SVG output
# ------------------------------------------------------------

def add_shape_elements(parent, shapes, annotate):
    for shape in shapes:
        if shape[0] == "poly":
            points = " ".join(f"{x:.4f},{y:.4f}" for x, y in shape[1])
            SubElement(parent, "polygon", {"points": points, **CUT_STYLE})
        elif shape[0] == "rect":
            _, x, y, w, h = shape
            SubElement(parent, "rect", {
                "x": f"{x:.4f}", "y": f"{y:.4f}",
                "width": f"{w:.4f}", "height": f"{h:.4f}", **CUT_STYLE
            })
        elif shape[0] == "rrect":
            _, cx, cy, length, width, angle = shape
            SubElement(parent, "rect", {
                "x": f"{-length / 2:.4f}", "y": f"{-width / 2:.4f}",
                "width": f"{length:.4f}", "height": f"{width:.4f}",
                "transform":
                    f"translate({cx:.4f},{cy:.4f}) rotate({angle:.4f})",
                **CUT_STYLE
            })
        elif shape[0] == "line" and annotate:
            _, x1, y1, x2, y2 = shape
            SubElement(parent, "line", {
                "x1": f"{x1:.4f}", "y1": f"{y1:.4f}",
                "x2": f"{x2:.4f}", "y2": f"{y2:.4f}", **GUIDE_STYLE
            })


def write_sheet(path, sheet_w, sheet_h, placements, annotate,
                offset=(0.0, 0.0), footer=None):
    """Write one SVG sheet; placements are (name, shapes, w, h, x, y)."""
    sheet = Element("svg", {
        "xmlns": "http://www.w3.org/2000/svg",
        "width": f"{sheet_w}mm",
        "height": f"{sheet_h}mm",
        "viewBox": f"0 0 {sheet_w} {sheet_h}"
    })
    if annotate:
        SubElement(sheet, "rect", {
            "x": f"{PAGE_MARGIN}", "y": f"{PAGE_MARGIN}",
            "width": f"{sheet_w - 2 * PAGE_MARGIN}",
            "height": f"{sheet_h - 2 * PAGE_MARGIN}",
            **FRAME_STYLE
        })
    for name, shapes, w, h, px, py in placements:
        group = SubElement(sheet, "g", {
            "transform":
                f"translate({px + offset[0]:.4f},{py + offset[1]:.4f})"
        })
        add_shape_elements(group, shapes, annotate)
        if annotate:
            label = SubElement(group, "text", {"x": "2", "y": "5",
                                               **TEXT_STYLE})
            label.text = name
    if footer:
        note = SubElement(sheet, "text", {
            "x": f"{PAGE_MARGIN}", "y": f"{sheet_h - 4}",
            "font-size": "3.2", "fill": "#666666",
            "font-family": "sans-serif"
        })
        note.text = footer
    ElementTree(sheet).write(path, encoding="unicode", xml_declaration=True)

# ============================================================
# JOINT GEOMETRY HELPERS
# ============================================================

def intervals(length, margin=EDGE_MARGIN,
              finger_width=FINGER_WIDTH, pitch=FINGER_PITCH):
    """Return tab intervals measured from 0 along an edge."""
    result = []
    pos = margin
    while pos + finger_width <= length - margin:
        result.append((pos, pos + finger_width))
        pos += pitch
    return result

def reverse_intervals(edge_length, items):
    """Convert intervals for an edge traversed in the reverse direction."""
    return [(edge_length - b, edge_length - a)
            for a, b in reversed(items)]

def edge_profile(p0, p1, tab_intervals, outward, depth):
    """
    Trace one panel edge from p0 to p1.
    At each tab interval, the outline steps outward by 'depth'.
    """
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    edge_length = math.hypot(dx, dy)
    ux, uy = dx / edge_length, dy / edge_length
    ox, oy = outward

    points = [p0]
    cursor = 0.0

    for a, b in tab_intervals:
        if a > cursor:
            points.append((p0[0] + ux*a, p0[1] + uy*a))

        points.append((p0[0] + ux*a + ox*depth,
                       p0[1] + uy*a + oy*depth))
        points.append((p0[0] + ux*b + ox*depth,
                       p0[1] + uy*b + oy*depth))
        points.append((p0[0] + ux*b, p0[1] + uy*b))
        cursor = b

    points.append(p1)
    return points

def ramp_outline(part, length, width, long_edge_tabs):
    """Ramp panel with matching tabs along both long edges."""
    points = [(-RAMP_LOWER_EXTENSION, 0.0)]
    points += edge_profile((0.0, 0.0), (length, 0.0),
                           long_edge_tabs, (0.0, -1.0), TAB_DEPTH)[1:]
    points.append((length, width))
    reversed_tabs = reverse_intervals(length, long_edge_tabs)
    points += edge_profile((length, width), (0.0, width),
                           reversed_tabs, (0.0, 1.0), TAB_DEPTH)[1:]
    points.append((-RAMP_LOWER_EXTENSION, width))
    part.polygon(points)

def side_wall_outline(part, bottom_tabs):
    """Kinked side wall following the floor profile (flat, then slope).

    Local coordinates: x measured from the mouth, y downwards on the
    sheet.  The top edge stays WALL_TOP above the floor surface.  The
    bottom edge sits at floor level on the flat section (with tabs into
    the base plate) and SKIRT below the surface on the slope (meat for
    the ramp slots).
    """
    slope_bottom = WALL_TOP + SKIRT
    points = [(0.0, 0.0), (FLAT_LENGTH, 0.0)]

    # Top edge climbing to the deposit end.
    points.append((TOTAL_LENGTH, -RISE))

    # Deposit end edge.
    points.append((TOTAL_LENGTH, slope_bottom - RISE))

    # Bottom edge back down the slope (no tabs).
    points.append((FLAT_LENGTH, slope_bottom))

    # Step up to floor level at the junction.
    points.append((FLAT_LENGTH, WALL_TOP))

    # Flat bottom edge with base tabs, traversed back to the mouth.
    points += edge_profile(
        (FLAT_LENGTH, WALL_TOP), (0.0, WALL_TOP),
        reverse_intervals(FLAT_LENGTH, bottom_tabs),
        (0.0, 1.0), TAB_DEPTH
    )[1:]
    part.polygon(points)


def straight_wall_outline(part, length, height, bottom_tabs):
    """Straight rectangular wall with tabs along its bottom edge."""
    points = [(0.0, 0.0), (length, 0.0), (length, height)]
    points += edge_profile(
        (length, height), (0.0, height),
        reverse_intervals(length, bottom_tabs),
        (0.0, 1.0), TAB_DEPTH
    )[1:]
    part.polygon(points)

# ============================================================
# JOINT POSITIONS
# ============================================================

# Tabs along the flat bottom of the side walls (into the base plate).
side_bottom_tabs = intervals(FLAT_LENGTH, margin=25.0)
# Tabs along the long edges of the ramp panel (into the side walls).
ramp_tabs = intervals(RAMP_LENGTH, margin=20.0)

# ============================================================
# BUILD THE PARTS (each in its own local coordinate system)
# ============================================================

def make_side_wall(name, cut_paths=True):
    """Kinked side wall with slots along the slope for the ramp tabs."""
    part = Part(name)
    side_wall_outline(part, side_bottom_tabs)
    for a, b in ramp_tabs:
        s = (a + b) / 2
        part.rotated_rect(
            FLAT_LENGTH + s * math.cos(RAMP_ANGLE) + WOOD_THICKNESS * math.sin(RAMP_ANGLE) / 2,
            WALL_TOP - s * math.sin(RAMP_ANGLE) + WOOD_THICKNESS * math.cos(RAMP_ANGLE) / 2,
            slot_dimension(b - a) if cut_paths else b - a + FIT_CLEARANCE,
            SLOT_THICKNESS if cut_paths else WOOD_THICKNESS + FIT_CLEARANCE,
            -math.degrees(RAMP_ANGLE)
        )
    return part


def build_ramp_parts(cut_paths=True):
    """Wooden tray and slotted attachment curtain."""

    # 1. Base: flat collection floor with slots for the side walls and stop.
    base = Part("BASE")
    base.rect(0.0, 0.0, BASE_LENGTH, BASE_WIDTH)

    # Slots for the two long side walls.
    side_slot_width = SLOT_THICKNESS if cut_paths else WOOD_THICKNESS + FIT_CLEARANCE
    for y_centre in SIDE_WALL_CENTRES:
        for a, b in side_bottom_tabs:
            slot_length = slot_dimension(b - a) if cut_paths else b - a + FIT_CLEARANCE
            base.rect(
                JUNCTION_MEAT + (a + b) / 2 - slot_length / 2,
                y_centre - side_slot_width / 2,
                slot_length,
                side_slot_width
            )

    # Transverse slot for the bottom stop near the low end.
    stop_slot_width = SLOT_THICKNESS if cut_paths else WOOD_THICKNESS + FIT_CLEARANCE
    base.rect(
        JUNCTION_MEAT - stop_slot_width / 2,
        1.5 * WOOD_THICKNESS,
        stop_slot_width,
        RAMP_WIDTH
    )

    # 2 & 3. Side walls.
    side_walls = [make_side_wall("SIDE WALL A", cut_paths),
                  make_side_wall("SIDE WALL B", cut_paths)]

    # 4. Ramp: tabs along both long edges.
    ramp = Part("RAMP")
    ramp_outline(ramp, RAMP_LENGTH, RAMP_WIDTH, ramp_tabs)

    curtain = Part("CURTAIN")
    curtain.rect(0.0, 0.0, RAMP_WIDTH, APRON_HEIGHT)
    slot_width = slot_dimension(TONGUE_WIDTH) if cut_paths else TONGUE_WIDTH + FIT_CLEARANCE
    slot_height = SLOT_THICKNESS if cut_paths else WOOD_THICKNESS + FIT_CLEARANCE
    curtain.rect((RAMP_WIDTH - slot_width) / 2,
                 DEPOSIT_HEIGHT - ROVER_DECK_HEIGHT - WOOD_THICKNESS / 2 - slot_height / 2,
                 slot_width, slot_height)

    stop = Part("BOTTOM STOP")
    stop.polygon([(0, 0), (3, 0), (3, -WOOD_THICKNESS),
                  (RAMP_WIDTH - 3, -WOOD_THICKNESS), (RAMP_WIDTH - 3, 0),
                  (RAMP_WIDTH, 0), (RAMP_WIDTH, WALL_TOP), (0, WALL_TOP)])

    return [base, *side_walls, ramp, curtain, stop]


def main(output_dir=None):
    output_dir = Path(output_dir) if output_dir else (
        Path(__file__).resolve().parents[1] / "rover_panel_design")
    output_dir.mkdir(parents=True, exist_ok=True)
    all_parts = build_ramp_parts()

    master_placements = []
    cursor_y = 10.0
    master_width = 0.0
    for part in all_parts:
        shapes, width, height = normalize_shapes(part.shapes)
        master_placements.append((part.name, shapes, width, height, 10.0, cursor_y))
        cursor_y += height + 10.0
        master_width = max(master_width, width + 20.0)
    master_height = cursor_y

    output_file = output_dir / "ramp_cutting_template.svg"
    write_sheet(output_file, master_width, master_height, master_placements,
                annotate=False)
    print(f"Created {output_file} ({master_width:.0f} x {master_height:.0f} mm sheet)")

    pieces = []
    for part in all_parts:
        fit = pieces_that_fit(part, USABLE_W, USABLE_H)
        for index, piece in enumerate(fit, 1):
            if len(fit) > 1:
                piece.name = f"{part.name} {index}/{len(fit)}"
            shapes, width, height = normalize_shapes(piece.shapes)
            pieces.append((piece.name, shapes, width, height))

    pages = pack_pieces(pieces)
    for page_no, page in enumerate(pages, 1):
        path = output_dir / f"ramp_a4_page_{page_no}.svg"
        footer = (f"Ramp paper mock-up: page {page_no} of {len(pages)}. "
                  "Print at 100% scale on A4 portrait. "
                  "Red = cut, blue dashed = tape join.")
        write_sheet(path, PAGE_W, PAGE_H, page, annotate=True,
                    offset=(PAGE_MARGIN, PAGE_MARGIN), footer=footer)
        print(f"Created {path}: " + ", ".join(name for name, *_ in page))

    print()
    print(f"Collection floor: {FLAT_LENGTH - SLOPE_JUNCTION_GAP:.1f} mm, level, "
          f"top at {COLLECTION_HEIGHT:.0f} mm (wall tops at "
          f"{COLLECTION_HEIGHT + WALL_TOP:.0f} mm)")
    clearance = SLOPE_JUNCTION_GAP - RAMP_LOWER_EXTENSION * math.cos(RAMP_ANGLE)
    print(f"Flat-to-slope clearance: {clearance:.1f} mm nominal")
    print(f"Deposit edge at {DEPOSIT_HEIGHT:.0f} mm (wall tops at "
          f"{DEPOSIT_HEIGHT + WALL_TOP:.0f} mm), rise {RISE:.0f} mm")
    print(f"Overall tray length: {TOTAL_LENGTH:.1f} mm")
    print(f"Ramp underside at the deposit end: {DEPOSIT_HEIGHT - WOOD_THICKNESS:.1f} mm; cover tongue aligns with a side wall at {ROVER_DECK_HEIGHT:.0f} mm")
    print(f"Curtain: {RAMP_WIDTH:.0f} x {APRON_HEIGHT:.0f} mm, slotted for the cover tongue and glued to the ramp side")


if __name__ == "__main__":
    main()