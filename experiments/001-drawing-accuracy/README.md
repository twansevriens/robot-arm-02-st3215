# Experiment 001 – Drawing Accuracy

**Project:** robot-arm-02-st3215  
**Date:** 2026-12-29  
**Status:** Preliminary, one drawing per setup

## Objective

Find out what limits the drawing accuracy of the arm, and test two ways to improve it:

- **Tape** on the pen holder's square shank, to remove play in its socket
- **`tune`**, a software correction for joints that stop short of their target

## Setup

| Item | Value |
|---|---|
| Servos | 3 x Waveshare ST3215, 12 V |
| Pen | Stabilo Pen 68, 29 mm out of the holder's front ring |
| Drawing | [`drawings/car.txt`](../../drawings/car.txt), 80 mm long, wheels 16 mm across |
| Paper | 5 mm squares |
| Drawing speed | 30 mm/s, the program's default |

| Car | Shank | Correction | `--drop` |
|---|---|---|---|
| 1 | Bare, 10.0 mm in a 10.3 mm socket | Off | Not recorded |
| 2 | Taped | Off | 4 mm |
| 3 | Taped | `tune` | 4 mm |

The pen was taken out and its height set again between cars 1 and 2.

## The correction

`tune` moves each joint to the same angle three times from each side, and reads where it stops.
Half the difference between the two sides is how far the joint stops short.
The middle of them is a fixed offset.

| Joint | Stops short | Fixed offset |
|---|---:|---:|
| Base | 0.22° | +0.06° |
| Shoulder | 0.35° | +0.27° |
| Elbow | 0.22° | −0.08° |

While drawing, the program aims past the target by the first value, in the direction the
joint is moving, and subtracts the second.

This is a small version of what Experiment 002 in
[robot-arm-01-micro](https://github.com/twansevriens/robot-arm-01-micro) does for an SG90,
but it uses the servo's own position sensor in place of a camera. It therefore can't see
bending or play beyond the servo.

## Measuring

`measure.py` works from one photo of all three drawings:

1. Fit the paper's 5 mm grid, and remove the perspective.
2. Find the middle of the ink line in every direction from each wheel's center.
3. Fit a circle, and take each point's distance from it.
4. Fit a smooth curve to four sloping lines of the body, and take the distance from that.

## Results

| | Planned | Car 1 | Car 2 | Car 3 |
|---|---:|---:|---:|---:|
| Left wheel, width x height (mm) | 16 x 16 | 15.7 x 16.3 | 15.6 x 17.5 | 16.3 x 16.4 |
| Right wheel, width x height (mm) | 16 x 16 | 14.4 x 15.3 | 14.2 x 17.7 | 16.1 x 15.5 |
| Distance from a true circle, RMS, left / right (mm) | 0 | 0.45 / 0.36 | 0.59 / 0.86 | **0.22 / 0.24** |
| Distance from a true circle, worst (mm) | 0 | 0.93 | 1.77 | **0.69** |
| Waviness of the sloping lines, RMS (mm) | 0 | 0.09 | 0.14 | 0.16 |

![The three cars with the planned path](three-cars.png)

- With `tune`, the wheels are rounder and the left one closes. A simulation made beforehand predicted 0.23 mm RMS for a wheel.
- Tape alone didn't make the wheels rounder.
- Neither change reduced the small steps in the sloping lines.
- Circles of 4 to 6 mm across still come out square.

## Limitations

- One drawing per setup, so differences between single drawings aren't known.
- Between cars 1 and 2 both the tape and the pen's height changed, so their effects can't be separated.
- Sizes from the photo are good to about 0.5 mm. That is an estimate.
- The fitted circle has a free radius, so its RMS shows roundness and not size.

## Next

Draw the same car at 15 mm/s. If the steps in the sloping lines get closer together or fade,
they come from timing or vibration. If they stay the same, the joints are sticking and jumping.

## Files

| File | Description |
|---|---|
| `photo.jpg` | The three drawings |
| `measure.py` | Measures them and writes `results.csv` |
| `results.csv` | All the values |
| `three-cars.png` | The straightened drawings with the planned path in orange |
