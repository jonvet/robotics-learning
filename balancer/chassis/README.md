# Balancing robot chassis

Print one lower tray and one upper frame. The four-AA pack sits between the motors on the lower tray. The upper frame supports the kit’s plastic holder. Keep the GY-521 plugged into the breadboard and the breadboard wired to the RedBoard.
The [SolidCraft model](balancer.sc) contains the two printed parts in assembly position.

![Assembled chassis, printed parts, and the GY-521 on the upper breadboard](assembly.png)

## Additional hardware

| Quantity | Item | Use |
| --- | --- | --- |
| 4 each | M3 × 30 mm low-profile screws and M3 nuts | Gearmotors |
| 4 | M3 × 12 mm button-head screws | Upper frame |
| 2 | (Optional) Reusable battery straps, 5–8 mm wide and about 250 mm long | Battery holder |
| 4 | (Optional) Small 2.5 mm cable ties, about 100 mm long | Corners of the kit board holder |

Instead of the battery straps and cable ties, you can also use double sided 

## Assembly

1. Thread each battery strap through a pair of slots across the tray. Leave both straps open.
2. Put one gearmotor against the outside of each side wall. Point the motor terminals up. Align the inner shaft with the gap between the two mounting lugs. Install two M3 × 30 mm screws per motor, with the low heads toward the wheel and the nuts inside. Tighten only until the motor stays in place. Fit each wheel and turn it by hand to check clearance.
3. Centre the battery pack over the axle and fasten both straps. You can loosen the straps and move the pack forward or back to adjust balance. Keep the straps and wires clear of both wheels.
4. Place the upper frame on the tall posts with its guides up. Fit the four M3 × 12 mm screws into the recessed holes. The screws form threads in the printed pilot holes. Start them straight and tighten by hand.
5. Place the wired kit holder between the guides with the GY-521 in its existing breadboard position. At each corner, pass a cable tie through the two adjacent slots and over the bare corner of the holder. Put the tie head below the frame. Route the leads around the frame and leave the USB socket and motor switch accessible.
6. With the motor switch off, repeat the upright and forward-lean calibration in [the robot sketch](../balancer.ino). Lift the wheels for the direction test before the first balance test.

![3D Rendering](installed-robot.png)
