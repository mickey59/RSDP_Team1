# Rover panel fit-check design

This is a prototype, not a validated load-bearing design. Check the fit with a
cardboard or scrap-wood mock-up before cutting or operating the arm. The moving
arm, the ramp and vehicle motion apply loads that have not been tested or
calculated. Check the attachment, glue, NUC enclosure and rover stability
before use; add reinforcement or mechanical arm fasteners as needed.

## Files

- `panel.step`: the nine wooden parts in their assembled positions.
- `layout_preview.step`: the same assembly with an approximate box for the NUC
  and, when supplied, a G20 arm base. The camera is on a separate rocker mount
  and is not shown in this preview.
- `ramp_panel_preview.step`: the ramp centered across the rover with a slotted
  curtain hanging from the cover tongue and glued to the ramp side. This export
  contains no rover geometry.
- `rover_ramp_panel_preview.step`: optional rover CAD with the cover, NUC
  envelope and ramp; it includes the G20 base only when supplied.
- `ramp_cutting_template.svg` and `ramp_a4_page_*.svg`: ramp-only cutting layout
  and tiled paper mock-up pages, including the 10 mm high bottom stop.
- `bottom.dxf`: the single floor panel, including the 60 mm wide ramp tongue.
- `nuc_side_cut_two.dxf`: cut two windowed side walls.
- `nuc_front.dxf` and `nuc_back.dxf`: cut one windowed wall of each.
- `nuc_roof.dxf`: cut one removable roof with tie slots and four LiDAR holes.
- `nuc_ledge_cut_three.dxf`: cut three removable roof supports.
- `laser_sheet.svg`: all nine wooden pieces arranged on a single cutting sheet.
  Red paths are cuts; there are no labels or guides.
- `combined_laser_sheet.svg`: the nine panel pieces, six ramp pieces and five
  100 mm rocker-camera pieces together, with red cut paths only.
- `mockup_a4.pdf`: actual-size A4 paper templates of all outlines.
- `mounting_guide.png`: a previously generated labelled top view comparing the
  lower panel with the rover deck and its 20 modelled raised screws. It is not a
  cutting template. Regeneration requires both external rover and G20 STEP files.

The panel-only SVG is 350 x 448 mm, with at least 10 mm between pieces and around the
sheet edges. Check it fits the laser bed before using it. The DXFs are in
millimetres and remain available as individual part outlines if a different
arrangement is needed. The largest outline is approximately 323 x 190 mm.
Check the actual sheet thickness and fit before cutting full parts. The drawing
assumes a kerf of 0.15 mm per side for the wall-to-floor joint slots and the
LiDAR mounting holes.
Cut a joint test first; do not apply kerf compensation a second time to those
features. Other holes and the perimeter are nominal cut paths and also change
size with kerf.

The combined SVG is approximately 764.3 x 492 mm. Import it at 100% in
millimetres, without scaling, and check its size and placement against the
laser bed and material before cutting. If it does not fit, rearrange or split
the parts into separate sheets in the laser software. It preserves the cut
paths and kerf assumptions of each original design; do not apply kerf
compensation a second time to already compensated features. Check inner cuts
are made before outer profiles, and test the material and joints first.

For a paper mock-up, print `mockup_a4.pdf` at 100% or actual size, not "fit to
page". Measure the 50 mm scale line on each printed page. The floor panel is
tiled across two sheets; align the outlines and the 10 mm overlap
marked by the blue dashed lines, then tape them together. Repeated pieces are
drawn once with the required quantity in the page heading. The PDF is for a
mock-up; use the DXF files for laser cutting.

## Layout and assembly

The model uses rover CAD coordinates: the front is negative Y. The panel sits
on the deck; it extends 5 mm past the front deck and the 3 mm floor's
tongue extends another 3 mm. The modelled rover nose projects 2 mm past the
front deck edge, so the tongue tip projects about 6 mm past the nose. The
floor and tongue are one piece. The tongue is nominally 60 x 3 mm and passes
through the slot in the vertical curtain, which is glued to the ramp side near
its midpoint. The ramp is turned 90 degrees in plan and centered across the
rover. The 3 mm projection is nominally flush with the outside face of the
3 mm curtain; it is not flush with the rover nose. Check the slot fit, glue
joint, strength and clearances physically before use.
The 71 mm wide bottom stop has a 3 mm deep tongue that fits into the transverse
slot at the low end of the base. Its ends meet the side walls and its top is
level with their 10 mm height. Check the fit and bond the joints after a test
cut. The slope attaches at the opposite end. The ramp's 71 mm nominal floor width is narrower than
the 80 mm blocks currently used in the simulation; their fit has not been resolved.
The flat floor stops 2.5 mm short of the sloped ramp in the model. Check the
gap after cutting, and check that blocks pass across it without catching.

The floor is a single 3 mm panel. Its stiffness and strength with the moving
arm have not been verified; check them before operation and reinforce if needed.
The rover's upper plate has a grid of mounting inserts. This design does not
copy that grid: the panel is held by six selected cover screw locations
instead. The small panel holes are clearance for those six screw shafts; the
larger openings clear other screw heads or fittings underneath. The rectangular
slots are for the wooden joints. These have different purposes and therefore
different sizes. Whether the six cover fasteners safely carry the arm loads
has not been verified.

The six 4.8 mm holes line up with existing M4 cover screw locations. Remove the
six original screws, place the assembled panel on the
rover, and insert suitable longer M4 screws through the wood into the same
rover threads. The screw heads clamp the panel; the holes in the wood are not
threaded. Removing those six screws releases the panel assembly; disconnect
any cables first. The replacement screws need roughly 3 mm extra length for
the wood, plus any washer thickness. Check their actual thread,
engagement and depth before installation. Do not drill the rover or use screws
that bottom out or damage the covers, seals or electronics. The front cover uses
square nuts in the rover assembly; check that they remain in place when the
original screws are removed. The larger openings clear other raised
hardware, the antenna fitting and the top USB-C connector. Check the actual
connector and plug clearance; the original camera and covers must remain usable.
The modelled screw shafts are 4 mm in diameter, leaving 0.8 mm diametral
clearance in the nominal cut paths. Check the actual screws and laser kerf. The
assembled layout clears a 9 mm diameter head and a 7 mm diameter vertical tool
envelope at each mounting hole with the NUC in place. The G20 is close to the
front holes, so check the actual replacement screw heads, washers, screwdriver
and printed base before gluing. A head or washer larger than 9 mm has not been
shown to fit. Confirm that the chosen fasteners clamp the panel securely.

The two large openings in the rover plate are 23 mm in the CAD. The panel now
has two 24 mm nominal openings at those positions. The antenna fitting is about
9 mm across; the USB-C socket projects about 20 mm across at panel height.
The real fittings may differ from the CAD. Measure the actual plug and cable
bend: the G20 base intersects the previously assumed 32 mm plug-clearance
envelope. Do not assume the plug will fit without a physical test.

The two cover screws beside those openings are now also used to secure the
panel. Remove the original screws and insert suitable longer M4 replacements
through the 4.8 mm holes into the rover. Their heads clamp the panel from above;
the panel no longer needs large cut-outs around those heads. Check the actual
screws, fittings and laser fit with a scrap test cut before cutting a full panel.

In `mounting_guide.png`, red positions 1-14 are screws that stay in place;
their heads fit through the larger cut-outs. Some cut-outs join another opening
or open onto the edge instead of appearing as separate holes. Blue positions
15-20 are the six mounting screws: remove those original screws before placing
the panel, then fasten it using suitable longer replacements through the small
holes. The coloured dots mark centres, not the actual screw-head size. Check
all positions against the physical rover and paper mock-up before cutting.
Red positions 3 and 4 are under the glued G20. With a single 3 mm floor, their
existing heads rise about 0.26 mm above the floor and clash with the arm base.
Before fitting the floor, replace these two original screws with M4 screws of
the same thread and appropriate engagement, with heads no more than 2 mm high
and no more than 12 mm across. Check the real measurements, screw heads and
floor fit before gluing. Remove the entire panel assembly to reach these screws.
The two foremost cover screws clear a 7 mm diameter vertical
tool envelope; check the actual base, screwdriver and print tolerances before
gluing. The four rear
cover screws can be reached with a 7 mm tool with the NUC in place in the CAD.
Disconnect cables and remove the six blue-position
mounting screws to remove the complete panel and support.

The G20 base is centred across the rover, with its 150 mm dimension across and
its 110 mm dimension along the rover. It clears the two foremost cover screws
in the model but intrudes on the assumed USB-C plug space. Check the actual plug,
the arm's reach, ports and clearance
during motion. The G20 base is intended to be glued to the top panel, but the
glue joint, arm attachment and panel strength are not verified. Check them
before operating the arm and add mechanical fastening if necessary.

The NUC envelope is centred at Y = 85.5 mm, with its 117 mm dimension across
the rover and its front and rear ports facing the sides. Each side wall has a
96 x 30 mm window; the front and rear have 100 x 30 mm windows. The enclosure
is only 118 mm wide inside, leaving 0.5 mm per side around the quoted NUC.
Measure the actual NUC, feet, plugs and cable bends and check airflow and port
access before cutting. The windows are not proof of adequate cooling.

The roof underside is 48 mm above the floor, leaving 11.2 mm above the quoted
NUC height. The walls extend 15 mm above the roof surface. The roof has four
pairs of 6 x 3 mm nominal tie slots; the raised rim also has tie slots. The
roof simply rests on three supports and is not secured in the CAD. Tie it to
the rim and check the restraint and any load on top before moving the rover.
The strength of the roof, ledges, ties and their bolted joints is untested.

`../nuc_roof_retainer.scad` provides a separate printable washer for the
side-wall tie slots at Y = 49 or 122 mm. The slot center is 58 mm above the
floor and the roof top is 48 + 3 = 51 mm above it, so a 14 mm diameter washer
on a centered screw reaches the roof. Place it inside the wall, with an M3
bolt through the slot and washer, and secure it with a nut. The slot permits
slight vertical adjustment; check the actual cut dimensions and contact, and
avoid crushing the wood. This is an untested roof restraint, not a NUC hold-down.

The roof also has four holes for an assumed SLAMTEC RPLIDAR A3M1, centred on
the roof. The manufacturer's mechanical drawing specifies four M3 threaded
holes on a 29.5 mm radius at 45, 135, 225 and 315 degrees. The roof cut paths
are 3.1 mm diameter, intended to produce roughly 3.4 mm clearance holes with
the assumed kerf. Check the real LiDAR model, hole positions and fit with a
test cut. The wood is not threaded: insert suitable M3 screws from below into
the LiDAR. The drawing specifies 4 mm maximum thread depth; choose screw and
washer lengths so they cannot penetrate beyond that and damage the device.
Check screw-head clearance above the NUC, cable routing, the scan view, roof
strength and the restraint of the roof and LiDAR before use. Source: SLAMTEC
A3M1 datasheet, mechanical dimensions, page 16:
https://www.generationrobots.com/media/LD310_SLAMTEC_rplidar_datasheet_A3M1_v1.0_en.pdf

The left, right and rear walls tab into the floor and meet with butt joints.
After a fit test, bond those joints. The front wall also tabs into the floor,
but is removable: do not glue it; use the slots near its corners and in the
side walls for ties and verify it is held securely. The three 90 x 8 mm roof
ledges attach inside the two sides and rear with two M3 through-bolts, washers
and nuts each, using the nominal 3.4 mm holes. Do not glue the ledges: remove
the roof and ledges to lift the NUC out. Check actual fastener fit and access,
and avoid overtightening or crushing the wood. Disconnect cables first.

The walls and roof alone are not a tested NUC hold-down. Add and test a
removable hold-down, for example suitable hook-and-loop fastener on an
appropriate non-vented surface. No NUC hold-down is modelled.

The G20 base is 32 mm high in its STEP model. Its exact arm connectors and
the method of securing the arm to the base still need confirmation. The ramp
still needs a physical engagement and strength test.

The camera is on the separate rocker-mounted prototype, documented in
`../rocker_camera_design/README.md`. It is not included in the rover preview.
The arm base was modelled using a G20 reference; the NUC is a box envelope.
The preview is not a collision check for moving joints, plugged-in cables or
the complete camera field of view.
Battery access requires removing the panel. Keep access to controls, wiring,
suspension and wheels, and verify those clearances on the real rover.

## Regeneration

With CadQuery, ezdxf and Matplotlib installed in a Python environment, run from
the workspace root:

```sh
python -m design.cad.panel.build_rover_design
```

This regenerates the panel DXFs, STEP files and mock-up PDF, the ramp SVG
cutting and A4 files, the 100 mm camera-holder files, and the combined cutting
sheet. The layout preview includes the NUC envelope but no arm base by default.

Optional `--rover-step`, `--g20-step` and `--rocker-step` arguments accept paths
to external STEP files. The rover preview requires `--rover-step`, the mounting
guide requires both `--rover-step` and `--g20-step`, and the rocker preview
requires `--rocker-step`. The mounting guide expects the same Leo rover CAD
assembly used for the original design, including its solid ordering. These
reference models are not bundled in the project.

The generated previews do not prove physical strength, material fit or cable clearance.