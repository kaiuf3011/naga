Smart Furnace & Material Analysis System - 3D print set
Scale 30 mm per model unit; assembled line about 520 mm long. All files in millimetres, already flat on the bed.

FILES (6 prints)
Part1_Charging.stl               187 x 94 x 133   4 square hoppers with open feed holes on top, frame,
                                                  covered stand cabinet (doors, vents), travelling conveyor
                                                  -> needs a bed of at least 190 mm
Part1b_Standalone_Scale.stl       36 x 27 x  34   weighing scale with bowl (NOT attached to anything)
Part2_Furnace.stl                 95 x 94 x  89   square furnace body, open-top chamber, crucible, coil, window, gas
Part2b_Furnace_Lid.stl            62 x 66 x  13   hinged lid - prints flat, top side up
Part3_Casting_Cooling.stl        109 x 94 x  61   pour channel, bar/coin/ring moulds, cooling chamber, water tank,
                                                  closed polishing chamber with viewing window + buffing wheel
Part4_Analysis_Laser_Output.stl  148 x 94 x  98   XRF + camera gantry, laser enclosure, output + certificate, HMI cabinet

CHECKED BEFORE EXPORT
- Every STL is one closed, watertight, manifold solid with consistent normals (no repair needed).
- No wall or feature thinner than 1.37 mm except a few mm2 of tapered edges (bowl rim, XRF top edge).
- No floating islands: every feature is connected and grows from the bed or from something below it.
- Bridges are at most about 40 mm (gantry beam, laser roof, cooling roof); the conveyor now rests on the stand cabinet.
- Hopper feed holes: 12 x 12 mm opening, 19 mm deep, 1.5 mm walls; open top, so no supports needed inside.
- Hinge: lid swings 0-120 degrees without touching the body (min clearance 0.6 mm). Pin holes measure 2.02 mm.
- Pegs/sockets: 0.25 mm clearance per side; no part touches its neighbour except through the pegs.

RECOMMENDED SETTINGS (PLA, 0.4 mm nozzle)
Layer 0.2 mm | 3 walls | 15 % infill | brim 3 mm on Part 1 (tall, thin frame posts)
Supports: designed to print WITHOUT supports. If your printer bridges poorly, use
"tree supports, build plate only" - they only touch the gas pipes, laser roof and gantry.
Print the lid on its own, top side up. Print the scale on its own.

ASSEMBLY
1. Lid hinge: push a 50-55 mm piece of 1.75 mm filament (or a 2 mm rod) through the three
   knuckles at the back of the furnace. Melt or trim the ends. If the hole is tight, run a 2 mm drill through.
2. Push parts together in order 1-2-3-4: two 8 mm pegs per joint. Sand the pegs lightly if your
   printer has elephant's foot. Glue is optional.
3. Stand the scale in front of the hoppers - it is not connected to the machine.

SmartFurnace_Print.blend has every part; the lid's origin is on the hinge (rotate X to open).
build_furnace_print.py rebuilds everything inside Blender (set OUT_DIR at the top to export STLs).
