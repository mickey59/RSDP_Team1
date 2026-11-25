# Brush clamp prototype

This prototype combines a split brush clamp with a nine-hole mounting face for
LEGO Technic friction pins, part 2780. Its fit, retention and robot clearances
have not yet been verified on the physical arm. Do not operate the robot with
it until those checks and appropriate load testing have been completed.

Open `brush_clamp.scad` in OpenSCAD. Set `part` to `assembly`, `bottom`, or
`top` to view the assembly or export the respective print-oriented component.
The STL files are generated from the default parameters. `dimensions.svg` is
a dimensioned drawing of those defaults.

The handle axis is the X axis. The 8.2 mm channel has a 0.8 mm split gap and
the two bolt holes are 16 mm apart. The bottom has 4.2 mm diameter by 5 mm deep
pockets intended for M3 heat-set inserts, plus 3.4 mm through-holes. Select
inserts whose manufacturer's recommended hole matches this pocket; tune and
test the pocket for the printer and inserts before use. The top has 3.4 mm
clearance holes. Select M3 screw length to suit the actual inserts; screws must
not bottom out. Tighten gradually and equally. Test the actual handle for slip
and rotation; a thin compliant liner or different channel diameter may be
needed. Liners require a correspondingly larger channel.

The bottom integrates a 35 mm diameter, 8.5 mm thick mounting face. Its nine
4.7 mm holes reproduce the positions and opening diameter measured from the
Pi flange mesh. The 8.5 mm thickness is a design choice for one end of the
approximately 16 mm long pin, not a measured robot dimension. The pin holes
extend another 2 mm where needed to provide clearance behind the face. The
brush handle stops against the back of the mounting face.

Print the two component STLs in PETG with at least four perimeters and adequate
infill. The bottom is oriented with its mounting face on the build plate, so
the pin holes and brush channel run vertically; its small horizontal M3 holes
may need minor support or cleanup. The top prints on its outside face. Print a
fit sample first: extrusion, shrinkage, insert dimensions and actual pin and
handle sizes affect the fit. Tune `mount_hole_diameter` for the printed fit;
do not alter the robot. Measure pin engagement and verify that the pins seat
fully without forcing the flange. In particular, check that the center pin
does not protrude into the brush channel and that all pin tips clear the top
plate. Test for looseness, slip and pull-out before
trying the assembly under load; friction pins are not screw fasteners and
their holding force has not been established for this task.

## Flange evidence and simulation model

The simulation loads `mycobot_280_pi.urdf`, whose `joint6_flange` uses
`mycobot_280_pi/joint7.dae`. Its mesh has a 0.001 scale transform, so its
coordinates are millimetres. Fitting circles to the z=0 face gives nine
openings of approximately 4.7 mm diameter at (x, y), in mm:

- (0, 0)
- (+/-5.625, +/-5.625), all four combinations
- (+/-11.25, 0) and (0, +/-11.25)

This is a 3-by-3 pattern rotated 45 degrees, with approximately 7.955 mm pitch.
Representative openings have radius 2.35 mm at z=0, 6.85 and 13.2 mm in the
mesh. The approximately 6 mm overall width listed for part 2780 is not a
measurement of the mating hole diameter. The mesh is triangulated and does
not establish real part tolerances or retention force. Check wrist motion,
pin engagement, the mounting face and the full tool envelope on the real arm.

The simulation also substitutes M5 `joint1.dae` and `joint5.dae` as visual
overrides via `replace_incompatible_visual_mesh`, whose docstring describes
Ogre rejecting polygon-only DAE meshes. The two Pi files contain `polygons`,
whereas their M5 substitutes contain `triangles`. The Pi URDF still supplies
the joints and remaining visual meshes, including the flange. The arm's
collision meshes are replaced separately by simplified collision proxies.
The M5 directory contains the only supplied STEP model. It has not been removed
because doing so would break the visual overrides and discard that source CAD.

## Checks performed

OpenSCAD rendered each component as a simple solid. Boolean checks showed no
interference between the two pieces, with a nominal 8 mm cylinder inside the
channel, or with nominal 3 mm bolt axes. Nine nominal 4.68 mm cylinders at the
measured flange centers clear the mounting face and 1.9 mm behind it. These
are geometric checks, not physical fit, slip, strength, printer tolerance, pin
retention, or wrist-clearance tests.