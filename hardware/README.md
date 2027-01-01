# Printed body parts

Four printed parts: three that replace the original body plates of a PhantomX MK-IV style hexapod with XL430-W250-T servos, and a shell that clips on top. They hold a Raspberry Pi 4, the U2D2 power hub, a BNO085 IMU, a Camera Module 3, two servo expansion boards, a 5 V converter and a 3S battery. The leg mounting holes are in the original places.

The whole robot, standing at 95 mm:

![The robot with its legs and shell: angled, from above, from the front and from the left](robot.png)

Under the shell, without the legs, showing where the boards go:

![The assembled body, without legs and shell](assembly.png)

| Part | Files | Size (mm) | PLA | Walls | Infill |
|---|---|---|---|---|---|
| Top deck | [STL](top_deck.stl) · [3MF](top_deck.3mf) | 228 x 142 x 15.4 | about 63 g | 3 | 10 % |
| Bottom tray | [STL](bottom_tray.stl) · [3MF](bottom_tray.3mf) | 233 x 146 x 20 | about 76 g | 3 | 10 % |
| Camera bracket | [STL](camera_bracket.stl) · [3MF](camera_bracket.3mf) | 46 x 17.6 x 15 | about 4 g | 4 | 25 % |
| Shell | [STL](shell.stl) · [3MF](shell.3mf) | 227 x 115 x 72.5 | 77 g as printed | 3 | 15 % |

Print in PLA with 0.2 mm layers, lying as the files lie. The decks and the bracket need **no supports**. The shell **needs supports**, see below. The bed must be at least 235 mm wide. The 3MF files carry the wall and infill settings; check that your slicer kept them. An STL always follows the slicer. PLA softens at about 55 to 60 °C, so keep the robot out of a hot car.

The legs are not included.

## The shell

A smooth, closed spider body with a 1.3 mm wall. Four clips hold it on the edge of the top deck, so it needs no screws.

- **Printing:** open side down, with supports inside it and under the rim. In Bambu Studio choose tree supports, and leave "on build plate only" off. Only the four clip tips touch the bed, so add a brim of 5 to 8 mm.
- **Removing the supports:** start in the middle and do the clips last. The layers run across the clips, so they can snap if you pry against them.
- **Fitting:** ease the clips on one side at a time. Keep the camera ribbon low over the USB jacks. The tallest cable may reach 35 mm above the deck.
- **Before the first walk:** put the robot on a stand and run Stand, Sit and Curl slowly. Watch that no leg touches the shell.
- **Top of the shell:** 83 mm above the hip plane, so 178 mm above the floor when standing at 95 mm.

## Before you use them

These parts were designed for one robot and are fitted to it. The strength figures behind them are simulation estimates, not load tests. Have someone qualified check the design, especially the battery wiring, before you rely on it.

The tray holds a lithium battery:

- The battery comes out only after the decks are unscrewed. Inspect it after any drop or hard knock, and stop using it if it is swollen, dented or warm.
- Charge it only with a balance charger, on a surface that cannot burn, unplugged from the robot, and stay with it.
- Keep the battery leads away from the underside of the 5 V converter board. Its solder tails are sharp and could wear through the insulation. Trim them and put a stiff insulating sheet, about 1 mm, under the board.
- There is no fuse in this design. An inline fuse right behind the battery plug is a good idea.

## Screws

The posts have pilot holes: the screws cut their own thread in the plastic. Drive them slowly and stop when snug.

| Where | Quantity | Screw |
|---|---|---|
| Raspberry Pi | 4 | M2.5 x 8 |
| IMU | 4 | M2.5 x 8 |
| U2D2 power hub board | 4 | M3 x 8 |
| 5 V converter board | 4 | M2.5 x 8 |
| Servo expansion boards | 4 | M2 x 6 |
| Camera | 4 | M2 x 6 |
| Camera bracket, from above | 2 | M3 x 10 (not longer) |
| Top deck and tray to the servos | 24 | the M2.5 screws of the original 3 mm plates. A longer screw can bottom out inside the servo |

The heads of the lower servo screws sit in recesses 5.6 mm wide and 5 mm deep.

## Exploded views

Every part and fastener by name. Screws are orange. All six legs are the same.

![Exploded view of the body: shell, electronics, decks, servos, battery and screws](exploded_body.png)

![Exploded view of one leg: coxa, femur and tibia with their servos, brackets, shells and screws](exploded_leg.png)

### Screws in one leg

| Screw | In one leg | In six legs | Where |
|---|---|---|---|
| M2 | 16 | 96 | straight into a servo horn or idler: coxa bracket and femur bracket on the horn side, femur plates on both sides |
| M2, longer | 8 | 48 | coxa bracket and femur bracket on the idler side, through the 3 mm spacer ring |
| M2 | 4 | 24 | two halves of the coxa shell to the coxa bracket |
| M2 with nuts | 2 | 12 | coxa bracket to femur bracket. Two are drawn, the number is not confirmed |
| M2.5 | 4 | 24 | femur plates, through the knee spacers and servo mount rings, to the femur servo |
| M2.5 | 4 | 24 | two halves of the femur shell to the tail of the femur servo |
| M2.5 | 4 | 24 | tibia, through the servo mount rings, to the tibia servo |

Every servo needs one **idler set, ROBOTIS HN11-I101** (18 in all), on the side opposite the driven horn. It is sold separately: an XL430-W250-T comes only with the horn. It has its own small screw, which is not in the table. Manuals, CAD files and shops for the servos and the other parts are in [section 2.8 of the documentation](https://mikedowney.github.io/HexStrider/pxhex/web/docs.html#links).

A printed 3 mm spacer ring (20.5 mm wide, 10.2 mm hole) sits between each metal bracket and the idler. On the horn side the bracket lies directly on the horn.

The leg parts and their screw holes come from the CAD assembly of the robot, which does not contain the screws. The screw sizes are worked out from the holes, so check size and length on your own parts. A screw that is too long can damage the servo.

## What fits where

| Item | Size it was made for |
|---|---|
| Servo pockets | XL430-W250-T: case 28.5 mm wide, screw pockets 2.65 mm deep with 15.5 mm between them |
| Gap between the decks | 34 mm, the height of the servo |
| Pi | 58 x 49 mm holes, 10 mm posts |
| Power hub board (48 x 57 mm) | 28.5 x 42 mm holes, 8.5 mm posts |
| IMU | Adafruit 4754, 20.3 x 17.8 mm holes, X arrow to the robot's right |
| Camera | Camera Module 3, 21 x 12.5 mm holes, tilted 10 degrees down |
| Servo expansion boards | 33 x 10.5 mm, 2 holes 29 mm apart |
| 5 V converter board (SunFounder DC-DC Module) | 44 x 27 mm (62 mm with its USB plug), 37.5 x 20 mm holes |
| Battery | 110 x 36 x 30 mm, including two hook-and-loop straps up to 22 mm wide |

## Assembly notes

- **Camera ribbon (150 mm):** over the USB jacks, down through the slot in the top deck, a loose U-turn below the camera and up into its connector. The lens then faces forward and the picture is upright. Keep it low over the jacks so that it fits under the shell.
- **Battery leads:** the main leads and the balance lead leave the rear of the battery on the robot's right, pass the outside of the converter board's posts and come out at the back. A zip tie through the right pair of slots behind the battery takes the pull.
- **Power input cable:** it comes in at the back, under the converter board, and is held by a zip tie through the left pair of slots. There it splits. The thick pair runs forward past the battery and up to the power hub. The thin pair loops back to IN+ and IN- on the converter board.
- **Under the converter board:** keep these wires off the solder tails, with the insulating sheet in between.
- **Servos:** bring the cables up through the openings first, seat the pads in all six servos, start all the screws, then tighten them evenly.

## If you cannot get the metal leg brackets

Every leg has two metal brackets, Interbotix IL-F2, bolted back to back at right angles. Together they make the coxa: one fork turns with the coxa servo, the other holds the femur servo. Two printed shells cover them and carry no load. The brackets were made for the older AX-12 servos (full name: BIOLOID AX Compatible Metal F2 Bracket, SKU IL-F2). Trossen Robotics sold them for $4.95 in 2023. In January 2027 that page was gone and no other shop with stock was found. Do not order from interbotix.com: it looked like an abandoned copy of the old shop. **Nobody has built the replacements below.** They are notes for whoever needs them.

**Sizes to keep** (from the CAD model of the robot; the 42 mm was also measured on the real part):

| What | Size |
|---|---|
| Distance from the coxa axis to the femur axis | 52.9 mm, `coxa_mm` in `config.json`. Each bracket gives half of it, 26.45 mm from its axis to its back |
| The two axes | at right angles to each other |
| Inside width of each fork | 42.0 mm |
| Outside width, depth, metal | 45.2 mm, 31.2 mm, 1.6 mm aluminum, about 11 g each |
| Horn and idler holes | 8 x 2.1 mm on a 16 mm circle (4 are used), one 8.2 mm hole in the middle |
| Servo with horn and idler | about 40 mm wide, not centered: 20.9 mm from the middle of the case to the face of the horn, 19.0 mm to the face of the idler |
| Spacer ring at the idler | printed, 3 mm thick, 20.5 mm wide, 10.2 mm hole |

**Option 1, the smallest change: have the same bracket made.** A laser cutting and bending service can make it from 1.6 mm aluminum. Everything else on the robot stays as it is.

![Flat sheet with holes and bend lines, and the bent bracket](leg_bracket.png)

| File | What it is |
|---|---|
| [`leg_bracket.step`](leg_bracket.step) | the bent bracket in 3D. Best for a shop that works out the flat sheet itself |
| [`leg_bracket_flat.dxf`](leg_bracket_flat.dxf) | the flat sheet in mm. Layers: CUT, BEND (center of each bend, do not cut), TAP_M2 |
| [`leg_bracket_flat_no_lips.dxf`](leg_bracket_flat_no_lips.dxf) | the same without the two short lips |

- Redrawn from the sizes in the CAD model of the robot, and within 0.6 mm of it everywhere (the difference is at the rounded corners). The original design is by Interbotix. **Nobody has made one from these files yet**, so order two and try them first.
- The flat sheet is worked out for an inside bend radius of 1 mm and a K factor of 0.42. A shop with another radius or factor must change it. What counts is the bent part: 42.0 mm inside and 26.45 mm from the axis to the back.
- All four folds go to the same side.
- The lips stiffen the back. At 4 mm they are shorter than many shops can bend. The version without them is easier to make and weaker, and how much weaker was not checked.
- The window in each arm is only 1.5 mm from the bend and may pull out of shape. If the shop objects, make it smaller on the side of the bend.
- 5052 aluminum bends well. 6061-T6 can crack at a radius this small.
- The 4 small holes are for M2 threads, which hold the printed shells.

**Option 2: one printed coxa** in place of both brackets, both shells and the rings.

- It can also be lighter. The parts that it replaces weigh about 67 g for each leg (brackets 23 g, shells 39 g, rings and screws 5 g, estimated). About 35 g looks possible, which is a guess and not a design.
- Keep the 52.9 mm, and the software needs no change. Old and new legs can then be mixed.
- Make the idler side 3 mm thicker on the inside, and the ring is not needed.
- The two forks stand at right angles, so one of them always prints in its weak direction, across the layers. Use thick roots with large radii, or split the part into two halves that lock into each other and are screwed together.
- It carries the whole leg and the full torque of the servo, 1.5 N·m at 12 V. If it breaks, that corner of the robot drops. PLA also creeps under a steady load, so consider PETG or a fiber-filled filament.
- Leave room for the servo cables and for a screwdriver at the horn and idler screws, and check that the femur still reaches its joint limits.
- Test one leg on a stand before the robot walks on it, and have someone qualified check the design.

**Option 3: the ROBOTIS hinge frame, FR11-H101K.** It is made for the XL430 and its set includes the idler, but it is not a drop-in part. It measures about 38 mm inside, 42 mm outside and 28.5 mm from the axis to the back (taken from the CAD model of a ROBOTIS arm, so check your own). That means:

- no spacer ring, because there is no room for it
- new shells, because the printed ones fit the IL-F2
- a coxa of about 57 mm: set `coxa_mm` to the distance that you measure, then check the joint limits and the clearances between the legs again
- new holes or a printed plate where the two brackets meet, because the hole patterns have not been compared
- a much higher price: $31.40 for each set in January 2027, and it was sold out

## Software settings

`config.json` is set for these parts since version 0.6.1. With the original two bottom plates, change them back:

| Setting | These parts | Original plates |
|---|---|---|
| `geometry.bottom_clearance_mm` | 25 | 33 |
| `pose.sleep_deg` | [0, -85, 80] | [0, -86, 86] |
| `imu.facing_deg` | 270 | as mounted |

Part numbers and alternatives for the converter, camera and IMU: [documentation, section 2.7](https://mikedowney.github.io/HexStrider/pxhex/web/docs.html#parts).
