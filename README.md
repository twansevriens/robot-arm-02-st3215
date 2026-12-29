# Three-servo robot arm

A 3D printed desk arm with three Waveshare ST3215 servos, made to learn
kinematics, trajectory planning and forces. It also draws.

![The arm](docs/arm.png)

- Base yaw, shoulder and elbow, with two equal 140 mm links and no offsets, so the maths fits on one page
- Reaches 280 mm, with the shoulder 100 mm above the table
- A pointer, an eyelet for hanging weights, and a holder for a Stabilo Pen 68
- One Python program that shows the numbers, plots them and moves the arm

## The maths

With `q1` base, `q2` shoulder and `q3` elbow, all zero when the arm points straight up:

```
r = 140 sin(q2) + 140 sin(q2 + q3)
z = 100 + 140 cos(q2) + 140 cos(q2 + q3)

x = r cos(q1)
y = r sin(q1)
```

The pen sits 35 mm to one side of the arm, which adds:

```
x = r cos(q1) + 35 sin(q1)
y = r sin(q1) - 35 cos(q1)
```

## Safety

- The arm drops when the power or torque goes off. Hold it up first.
- Clamp or weigh down the base. Keep hands, hair and faces out of its reach.
- Keep the power plug where you can pull it.
- Limits used here: base ±90°, shoulder ±105°, elbow ±115°. Stretched out level, hang no more than 200 g.
- This is a hobby design, checked by calculation and on one arm. Have someone qualified check it before you rely on it, above all before you load it.

## Parts to print

Made for a 256 x 256 mm bed, in PLA or PETG. The STL files in `cad/print` already lie the right way up.

| Part | Number | Walls | Infill |
|---|---|---|---|
| base_plate | 1 | 3 | 20% |
| drum | 1 | 3 | 15% |
| turntable | 1 | 4 | 25% |
| upper_front, upper_back | 1 each | 3 | 20% |
| fore_front, fore_back | 1 each | 3 | 20% |
| cap | 2 | 3 | 20% |
| pointer | 1 | 4 | 40% |
| weight_eye | 1 | 4 | 40% |
| pen_test, then pen_holder and pen_collar | 1 each | 4 | 20%, then 40% |
| board_cradle | 1 | 4 | 25% |
| usb_holder (optional) | 1 | 4 | 40% |

Print one cap first. It should be 24.5 mm across. Print the pen holder with a brim.

## Parts to buy

| Item | Number |
|---|---|
| Waveshare ST3215 servo, 12 V, 30 kg·cm | 3 |
| Waveshare servo driver board with ESP32 | 1 |
| 12 V DC supply, 5 A or more, 5.5 x 2.1 mm plug, center positive | 1 |
| Servo cable, about 30 cm | 2 |
| M20 steel nut, DIN 934, 30 mm across flats (weight for the base) | 7 |
| M2 x 6 screw (servo bags) | 16 |
| M3 x 6 screw | 12 |
| M3 x 10 screw | 6 |
| M3 x 12 screw | 9 |
| M3 x 16 screw | 7 |
| M3 x 20 screw | 1 |
| M2.5 x 6 screw (driver board's own) | 4 |
| Rubber feet, epoxy or gel super glue, zip ties | |

In place of the nuts you can screw the base to a board, 400 x 300 mm. Print
[the drilling template](docs/board_template.pdf) at 100%. The base then needs longer
screws: M3 x 20 for a 10 mm board, M3 x 30 for 18 mm.

[How to build it](docs/build.md)

## Moving it

The driver board needs Waveshare's ST firmware, since it ships with the SC one.
Give the servos IDs 1 (base), 2 (shoulder) and 3 (elbow). After every power-up, join
the board's Wi-Fi, open `192.168.4.1` and press **Start Serial Forwarding**.

On Windows, in the repository folder:

```
py -m venv armenv
armenv\Scripts\python -m pip install -r software\requirements.txt
```

Without an arm:

```
armenv\Scripts\python software\arm_lab.py fk 0 -20 90
armenv\Scripts\python software\arm_lab.py ik 180 0 60
armenv\Scripts\python software\arm_lab.py draw drawings\car.txt --tool pen
```

With the arm, using your own COM port:

```
armenv\Scripts\python software\arm_lab.py link --port COM6
armenv\Scripts\python software\arm_lab.py jog 1 5 --port COM6
armenv\Scripts\python software\arm_lab.py draw drawings\car.txt --tool pen --port COM6
```

Try `jog` on each joint first. If one turns the wrong way, flip its number in `SIGN`
near the top of `arm_lab.py`.

## Drawing

The sheet is 90 mm across and 60 mm up, with (0, 0) at the bottom left for someone
sitting opposite the arm. A drawing is a text file:

```
line    x y  x y  x y ...
box     x y  width height
circle  x y  radius
arc     x y  radius  from to
```

## How accurate it is

With `tune`, a 16 mm wheel stays within 0.7 mm of a true circle, and 0.23 mm on average (RMS).
[Experiment 001](experiments/001-drawing-accuracy/README.md) has the measurements.

![Three cars, before and after the correction](experiments/001-drawing-accuracy/three-cars.png)

- Joints stop 0.2° to 0.35° short. This is the main error, and `tune` measures and corrects it.
- Sloping lines still show small steps. The cause isn't known yet.
- The pen holder's shank has play in its socket. Tape alone didn't make the wheels rounder.

## Files

| Folder | Contents |
|---|---|
| `software` | `arm_lab.py` |
| `drawings` | Drawings for the arm |
| `cad/step` | Each printed part, to open in FreeCAD or other CAD |
| `cad/print` | The same parts, ready for the slicer |
| `cad/source` | The text the parts were made from (Partdown, in Claude's 3D Builds), handy for comparing versions |
| `experiments` | Tests on the real arm, with their data |
| `docs` | Build guide, drilling template and picture |

## Credits

- Designed with Claude.
- The servo model in `cad/source` was converted from `STS3215_03a.step` in
  [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), under the Apache 2.0 license,
  included beside it.
