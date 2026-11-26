# Rocker camera mount prototypes

This separate rocker mount has a base, two sides, a back and a top, made from
3 mm sheet. The 100 mm dimension is the clear distance between the upper face
of the base and the underside of the top. The camera mounting surface is
106 mm above the rocker top.

This is a fit-check design, not a validated mount. Make a paper or scrap-wood
mock-up before laser cutting. Check the strength, glue, vibration, fastener
engagement, suspension movement, wheels, cables, camera view and arm motion
on the actual rover before use. The 100 mm version especially may need
reinforcement. The moving rocker will move the camera relative to the chassis.

## Files and assembly

The `height_100mm` folder contains `base.dxf`, `top.dxf`, `back.dxf` and
`side_cut_two.dxf`, all in millimetres. Cut one of each except the side,
which needs two. `mount.step` shows the five assembled parts.
The optional `rocker_preview.step` shows them at an example position on an
externally supplied rocker, with an approximate 105 x 25 x 25 mm camera envelope. It is not a complete
rover or moving-arm preview. Print `mockup_a4.pdf` at actual size, check its
50 mm scale line, and align any tiled pages at the blue 10 mm overlap lines.

The rocker STEP has a 40 x 20 mm extrusion with two upper slot centres 20 mm
apart. The base has two 5.5 mm nominal holes on those centres, intended for
M5 screws down through the base into suitable extrusion slot nuts. The wood
is not threaded. Check that the actual slot nuts fit and engage properly;
choose screw lengths that clamp securely without bottoming out. The 10 mm
nominal holes in the top give access to those screws. Check the chosen screw
heads and screwdriver fit through them, and install the camera afterwards.

The top's 6.3 mm nominal cut-path hole is for a 1/4-20 camera screw inserted
upwards from inside the mount. Check screw length and the camera's permitted
thread engagement; a long screw can damage the camera. The sides and back
tab through the base and top; bond the joints after testing their fit. Their
back-to-side joints are simple butt joints. No glue, fasteners, washers or
nuts are modelled in the STEP files.

Joint slots and the camera screw hole assume 0.15 mm kerf per side, as in the
existing panel design. Other holes and outlines are nominal cut paths. Check
material thickness, laser kerf and fit with test cuts; do not compensate those
joint slots or the camera hole a second time without checking.

## Placement

The example is placed near one end of the supplied rocker, away from its
central pivot. The preview uses the rocker's own coordinates, and its camera
orientation is only an assumption. It does not show the whole rover, the
camera's true optical field of view, wheel travel, cables or the complete arm.
The rocker sits below the deck in the supplied rover CAD, so 100 mm of mount
height is not 100 mm above the deck. Check the location, forward direction and
all clearances through suspension and arm travel.

## Regeneration

With CadQuery, ezdxf and Matplotlib installed, run from the workspace root:

```sh
python -m design.cad.panel.build_rover_design
```

This regenerates the camera holder together with the panel, ramp and combined
laser sheet. To regenerate only the camera holder, run
`python -m design.cad.panel.generators.rocker_camera` instead. To generate the
optional rocker preview, pass `--rocker-step /path/to/rocker.step` to the
combined generator. The rocker reference model is not bundled.