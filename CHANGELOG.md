# Changelog

STEP and STL files don't show what changed inside them, so write it here: what, by how much, and why.

## Unreleased

- Experiment 001 added: drawing accuracy before and after tape and `tune`.
- `tune` confirmed on the real arm: wheels went from 0.73 to 0.23 mm off round (RMS).

## 1.0 - First drawings

The first version that was built, moved and drew a car.

### Printed parts
- **upper_back, fore_back:** screw pocket behind the servo's plain horn deepened to 4 mm and widened to 8.8 mm, since the center screw's head stood out.
- **turntable:** matching pocket deepened to 3.2 mm.
- **cap:** plug and pegs shortened.
- **drum:** corners of the cable opening rounded, since they were sharp.
- **board_cradle:** added, to turn the driver board so its power jack faces the opening.
- **usb_holder:** added, optional. Not yet built.
- **pen_test, pen_holder, pen_collar:** added, for a Stabilo Pen 68.

### Software
- Base direction flipped (`SIGN`), since servo 1 counted the other way.
- Moves follow the clock and read one joint at a time. Before, late orders arrived in bursts and the servos stopped answering.
- `draw` takes shapes on the command line as well as a file.
- `tune` added, to measure and correct joints that stop short. Checked in simulation, not yet confirmed on the arm.

### Known limits
- Base limited to ±90° by a short cable.
- The pen holder's shank has 0.3 mm of play.
- 29 mm of pen must stick out of the holder's front ring, or the height is wrong.
- The hole through the upper arm is too small for a servo plug, so route the cable before closing it.
