# Building the arm

Read the safety notes in the [README](../README.md) first.

Tools: PH1 screwdriver, 100 mm shaft, PH0 screwdriver, calipers, computer or phone with Wi-Fi, tweezers, kitchen scale, for the weights you hang, soldering iron and solder, multimeter.

## Before you print

### Check a servo before you print

Measure one servo. The parts fit a 45.2 x 24.7 x 35 mm case and 20 mm round horns.
Plug in a cable. There is room for a plug that stands up to 10 mm off the servo's back. If yours is taller, change the design first.

### Print one hub cap first

It should be 24.5 mm across. If it's over 0.2 mm out, calibrate the flow before the big parts.
Then press it into the first arm half you print. It should click in by hand.

## Steps

### 1. Give each servo its own number

New boards run software for SC servos. First, over USB, load the ST version with Waveshare's ESP32 download tool. Then unplug USB.
Every servo ships as ID 1, so connect one at a time.
Power the board with 12 V. Join Wi-Fi ESP32_DEV, password 12345678, and open 192.168.4.1.
Use Set New ID: 1 base, 2 shoulder, 3 elbow. Label each one. Unplug the power.

### 2. Fit both horns to each servo

Push the toothed horn onto the output shaft, and the plain one onto the back.
Fix each with its center screw from the servo's bag.
Any angle is fine. You set zero at the end.

### 3. Drop servo 1 into the drum

Turn the drum upside down.
Slide the servo in, output horn first, until it sits flat.
Its long end points away from the big opening.

### 4. Screw servo 1 in from above

Turn the drum over while you hold the servo.
Use four M2 x 6 screws. Stop when they're snug, since they bite into plastic.

### 5. Glue the seven nuts in

Put a dab of glue in each cup and press a nut in.
The 450 g of steel is there to steady the arm, so don't leave any out.
Let the glue set.

### 6. Screw the cradle to the floor

Fit its three caps over the floor's posts, with the open end toward the edge. The fourth post stays bare.
Poke through the thin skin in each cap. Drive three of the driver board's own M2.5 screws in slowly, just until they're snug.

### 7. Screw the USB holder to the floor (optional)

Fit it over the bare post, with its low foot against the cradle's side.
Drive the board's fourth M2.5 screw down the hole, just until it's snug. It breaks through a thin skin first.

### 8. Mount the driver board

The power jack points out over the edge of the floor.
Fix the board with four spare M2 x 6 screws from the servo bags. Stop as soon as they're snug.

### 9. Wire the USB socket to the board (optional)

Cut a USB cable about 12 cm from its USB-C plug. Strip the outer jacket back to the plug, so the four wires bend easily.
Solder red to V, white to D-, green to D+ and black to G. Cover each joint.
Before you connect a computer, check with a multimeter that no two pads touch, and that each reaches the plug.
Push the plug into the board's USB port.

### 10. Fix the USB socket in its holder (optional)

Push the socket back against its stop, mouth level with the holder's outer end.
Hold it with a zip tie through the tunnel, over its metal shell. Then put epoxy or hot glue along both sides and behind it. Don't use runny super glue, since it creeps into the socket.
Once it's set, plug a cable in and out. Nothing should move.

### 11. Plug servo 1 into the board

Leave the power unplugged for all wiring.
Either socket on the servo will do. The plugs fit one way only.

### 12. Feed a 30 cm cable up

Plug it into servo 1's other socket.
Pass its free end up through the curved opening in the deck, behind the horn.

### 13. Close the base

Unplug the power. Lower the drum so its big opening is around the power jack, and lead any USB cable out there. Check that no wire is pinched.
Drive six M3 x 10 screws from below. Then stick on the rubber feet.

### 14. Bolt the turntable to the horn

First thread the cable up through the slot in the tower.
Turn the horn until its four holes line up. Drive four M3 x 6 screws down inside the tower.
It should turn by hand without rubbing.

### 15. Lower servo 2 into the tower

The output horn faces the front, the side with two screw holes and the thin line.
Plug the cable from the base in through the open slot behind.
Leave a loose loop under the turntable, so it can swing 110° each way.

### 16. Screw servo 2 to the tower

Two M2 x 6 screws in front, and two behind.

### 17. Set servo 3 in the upper arm

Lay the back half on the table, open side up.
Lower the servo in, output horn up. Fix it with two M2 x 6 screws from behind.
Plug the last 30 cm cable into servo 3. Lead it through the slot into the hollow, and out of the long window at the back.

### 18. Join it to the shoulder

Hold the back half against servo 2's plain horn.
Turn the horn until the holes line up, and drive four M3 x 12 screws from behind.
Plug servo 3's cable into servo 2, with a loose loop behind the arm.

### 19. Add the upper arm's front

Seat it on the front horn. Tuck the cable into the hollow, clear of the posts.
Drive four M3 x 6 screws into the horn, then four M3 x 16 from behind to join the halves.
Last, two M2 x 6 into servo 3.

### 20. Swing the shoulder by hand

With the power off, move the arm slowly to 105° each way.
The cable must neither pull tight nor get caught. If it does, pull a little more slack through.

### 21. Add the forearm's back half

Hold it against servo 3's plain horn and line up the holes.
Drive four M3 x 12 screws from behind.

### 22. Add the forearm's front half

Seat it on the front horn. Drive four M3 x 6 screws into the horn, then three M3 x 16 from behind.

### 23. Push the refill into the pointer

Slide it in until it stops. The split nose springs open and holds it, with 6 mm sticking out.
Its ball should be 140 mm from the elbow's center, which is the length your equations use.
If it's loose, wrap it in a turn of tape.

### 24. Slide the pointer in

Push it in until the cross holes line up, and fix it with the M3 x 20 screw.

### 25. Press the two caps on

Their line points along the link.
To take one off, lift its edge with a thin blade. If one is loose, use a dot of glue.

### 26. Set zero with the arm upright

Power off, set the arrow to 0 and both links straight up, with the ticks on their lines. Keep hold of the arm and plug in 12 V.
On the web page, press Release, straighten the arm, then Set Middle Position for each ID.
Upright now reads 2048 on every servo.

### 27. Make the first moves slowly

Clamp or hold the base. Keep hands, hair and faces out of reach, and the plug where you can pull it.
The arm drops when power or torque goes off, so support it first.
Try 5° at low speed, one joint at a time. Stay within ±110° base, ±105° shoulder, ±115° elbow.

### 28. Swap tips to feel the forces

Undo the cross screw and fit the eyelet tip. Its hole is also 140 mm from the elbow.
Hang a small bag from it and start at 50 g. With the arm stretched out level, stay under 200 g. Compare each servo's load reading with your torque sum.

### 29. Try your pen in the test strip

Print the strip, let it cool, and take the pen's cap off.
The right hole lets the pen drop through by its own weight with the least wobble.
One dot is 8.5 mm, two dots 8.7, three dots 8.9. The holder is drawn for two dots, so if another is better, change its Pen hole size before you print it.

### 30. Put the pen in its holder

Print the holder standing on its front ring, with a brim.
With the collar in the holder's window, ears out, push the pen through from the end nearest the elbow.
Rest the collar on the front ring, with 29 mm of pen sticking out.
Tighten the M3 x 12 screw just until the pen can't slip in the collar. The pen should still slide 6 mm up and drop back by itself.

### 31. Fit the pen to the arm

Support the arm and unplug the power. Undo the cross screw, take out the pointer, and slide the holder in with the pen in front, over the elbow's cap.
Put the cross screw back.
The pen draws 35 mm to the side of the arm's middle, so your equations need that offset.
It touches the paper at the same height as the pointer, with 3 mm of slide left each way.
