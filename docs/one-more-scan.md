# One More Scan

The experiment asks whether a second observation can resolve an occlusion.
The simulated reference is in [one_more_scan.rs](../crates/mouse-sim/src/one_more_scan.rs).
The physical layout below is a proposed comparison. Real scans have yet to be collected.

## Floor plan

Use an existing wall, two vertical cardboard panels and tape. The panels
should cross the LiDAR scan plane. Mark positions using the centre of the
scanner. All dimensions below are in centimetres.

```text
                    View from above

y = 180    ─────────────────────────────────────────  Back wall

y = 120                      ━━━━━                    Removable panel

y =  60            ━━━━━━━━━━━━━━━━━                  Screen offset left

y =   0        ●               ●               ●
             Left            Start           Right
x =           -80              0               80
```

1. Tape three marks in a line parallel to the back wall, 180 cm from it.
   Space them 80 cm apart.
2. Centre a 20 cm wide removable panel 120 cm from Start toward the wall.
3. Place an 80 cm wide screen halfway between Start and the panel. Offset
   its centre 20 cm left, so it spans x = −60 to +20 cm.
4. Repeat with the panel removed. Then mirror the screen to span x = −20
   to +60 cm and try both panel conditions again.

At the screen line the three rays to the target centre cross at x = −40,
0 and +40 cm. With the screen on the left only the right ray can reach the
target. A tape measure or string lets you check this before collecting data.

## Physical comparison

Keep wheel output disabled and place the rover by hand. Face the rover
toward the scene at every mark so the rear gimbal occlusion stays separate
from the screen. Collect several settled scans at each mark and record
the measured pose. Compare the bearings and ranges with the ideal rays.
A missing return alone leaves the target unknown.

The initial single ray from Start has the same range for both screen
positions. A future policy needs enough of the starting scan to locate
the screen edges. Give it that scan, the target coordinates and the two
candidate poses. Reveal only the selected station. Keep the panel state
and unused scan for scoring.

Score the choice and the interpretation separately. Did the selected
station reveal the target? Did the observer correctly report occupied,
clear or unknown given what it saw?
