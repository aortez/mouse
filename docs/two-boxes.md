# Two Boxes

A stationary LiDAR can distinguish two staggered faces even when a camera
shows cardboard across the entire view. The unequal distances also make
a reversed mounting angle easy to detect.

## Layout

Measure from the centre of the scanner to each front face, parallel to the
rover's forward axis. Set both boxes upright and square to that axis. Each
is 30 cm wide, 60 cm tall and 13 cm deep. Their inner edges lie on the
centreline. Positive x points right and positive y points forward.

| Box | x extent (cm) | y extent (cm) |
| --- | --- | --- |
| Left | −30 to 0 | 30 to 43 |
| Right | 0 to 30 | 60 to 73 |

The simulated scanner casts 501 uniformly spaced rays in a horizontal
plane through both boxes. Each ray stops at the nearest surface, so a ray
on the centreline hits the left box. The room, chassis, sensor noise and
motion are outside this model. A simulated miss has range zero.

## Compare a capture

Use an unmodified stream of LD19 packets in a local file. The CLI reads
the file offline. It never opens a serial port or controls the rover.

```sh
cargo run --locked -- gym two-boxes
cargo run --locked -- gym two-boxes --recording recordings/raw.bin
cargo run --locked -- gym two-boxes --recording recordings/raw.bin --scans 1-30 --forward-deg 270
cargo run --locked -- gym two-boxes --recording recordings/raw.bin --scans 1-30 --forward-deg 90
cargo run --locked -- gym two-boxes --recording recordings/raw.bin --html > recordings/replay.html
```

- The decoder checks each 47-byte packet's CRC and interpolates its 12
  angles between the measured endpoints, including crossings of zero.
  Rotations run between raw-angle wraps. An incomplete prefix or suffix
  stays in the file. A gap inside a rotation stays a gap. A clean checksum
  count alone cannot establish that no packets were dropped.
- Scan numbers start at one and both ends of a selection are included.
  Use a stationary interval for comparison. A replay embeds all selected
  readings, so keep it local along with the source recording.
- Raw angles increase clockwise. Subtract the mounting angle to put
  straight ahead at zero. The default of 270° is a working estimate for
  this rover. Check it again after remounting the scanner.
- The CLI measures depth perpendicular to each face using
  `range × cos(bearing)`. It uses the interior angles −40° to −5° on the
  left and +5° to +20° on the right to avoid edges. The median excludes
  zero ranges. The count within 20 mm includes missing returns in its
  denominator. The tolerance is a diagnostic choice for this experiment.
- The replay draws ideal geometry in amber and physical returns in teal.
  After at least ten rotations, pink marks one-degree raw bins where every
  rotation had observations and every sample measured 1–60 mm. The preview
  can hide those points. It leaves the original samples and statistics
  intact. The space behind a possible obstruction remains unknown.

## Before applying a calibration

Check the angular convention with an asymmetric layout before fitting a
distance correction. Repeat with the same reference face on both sides
and at several known distances. Moving the rover relative to the room
helps distinguish a fixed part of the chassis from a nearby object. Check
camera poses separately before assigning any returns to the camera tower.

## Remove the boxes and measure the wall

Keep the scanner in place, remove both boxes, and record the newly visible
wall. Use the same mounting angle for both recordings.

```sh
cargo run --locked -- gym wall --recording recordings/wall.bin --before recordings/boxes.bin
cargo run --locked -- gym wall --recording recordings/wall.bin --before recordings/boxes.bin --html > recordings/wall.html
```

The fit uses all nonzero returns within 10° of forward. It estimates the
wall's depth on the centreline and the slope across the rover. A positive
angle means the right side is farther away. Check the overlay for objects
or openings before interpreting the result. A wall angled relative to the
rover cannot independently establish the mounting angle.

The CLI reports how many readings still match the nominal box depths, which
close returns persist across both recordings, and the range of fitted
depths across rotations. The optional `--before` file contributes all its
rotations to the text comparison. The replay shows its first complete
rotation as a fixed overlay. The pink markers describe the current recording.

Compare the centreline depth to a tape measurement taken from the LiDAR
centre along the same axis. Low variation between turns measures repeatability.
An independent measurement is needed to estimate absolute error.

## Turn the rover and recheck the wall

Rotate the rover in place by a known clockwise angle and capture the same
wall again. Pass `--turn-deg` with `--before` so the second ±10° fit centres
at `forward_deg − turn_deg` while the replay keeps rover forward pointing up.

```sh
cargo run --locked -- gym wall --recording recordings/right-turn.bin --before recordings/wall.bin --turn-deg 90
cargo run --locked -- gym wall --recording recordings/right-turn.bin --before recordings/wall.bin --turn-deg 90 --html > recordings/right-turn.html
```

Comparing the fitted wall angles before and after the turn estimates the
signed clockwise yaw change and the change in perpendicular scanner-to-wall
distance. Because the scanner sits at the front of the chassis ahead of the
turning centre, pivoting right moves the scanner away from a wall that
started in front of it; a single wall leaves motion parallel to its surface
unmeasured. Any 1–60 mm sectors that stay at the same raw sensor angles
across the turn belong to hardware mounted on the rover (such as the
pan-tilt bracket behind the scanner) rather than objects in the room.
