# Occupancy Map

Fuse stationary LiDAR sweeps from multiple poses into a 5 cm 2D log-odds
occupancy grid while keeping masked chassis sectors and missing returns
unknown.

## Simulated three-station survey

With no `--station` arguments, `mouse gym map` runs a simulated 3.2 m × 2.8 m
room containing an offset 60 cm × 30 cm box and a front-mounted scanner
with Mouse's rear gimbal occlusion (`raw [66°, 148°)`):

1. **Start** at `(0.00 m, 0.00 m, 0.0°)` — the rear gimbal mask leaves an
   unknown wedge behind the rover and the box hides the northeast wall.
2. **Pivot 90° right** at `(0.00 m, 0.00 m, +90.0°)` — fills in the initial
   rear blind wedge without erasing the previously mapped north wall when
   the masked sector rotates onto it.
3. **Step left past box** at `(-0.75 m, +0.35 m, +20.0°)` — reveals the
   free space and wall behind the box.

```sh
cargo run --locked -- gym map
mkdir -p work
cargo run --locked -- gym map --html > work/sim-map.html
```

## Fuse real LD19 captures

Supply one or more `--station FILE@X,Y,DEG` flags, where `X` and `Y` are
the chassis turning-centre coordinates in metres (`+x` right, `+y` forward
at `0°`) and `DEG` is the clockwise heading in degrees. Omitting `@X,Y,DEG`
defaults to `(0, 0, 0)`.

```sh
cargo run --locked -- gym map \
  --station recordings/wall.bin@0,0,0 \
  --station recordings/right-turn.bin@0,0,86.7

cargo run --locked -- gym map \
  --station recordings/wall.bin@0,0,0 \
  --station recordings/right-turn.bin@0,0,86.7 \
  --html > work/fused-map.html
```

## Calibration and invariants

- **Front scanner offset (`--offset-cm`, default `5.8`):** Transforms each
  chassis pose to the scanner centre before casting rays, so walls stay
  aligned across in-place turns rather than shifting by the swing radius.
- **Rear occlusion mask (`--mask`, default `66-148`):** Marks the rear
  pan-tilt pedestal and cable sector as masked. Pass `--mask none` to
  inspect what an unmasked scan would stamp behind the rover.
- **Unknown stays unknown:** Masked directions, zero-range packets, and
  sub-minimum returns (`< 8 cm`) contribute zero log-odds change. Free-space
  traversal stops half a cell short of each hit endpoint so range jitter
  across a cell boundary does not clear the wall cell in front of it.
- **Frontiers:** Free cells 4-connected to unknown cells highlight the
  boundaries where another viewpoint can still reveal new floor or wall.
