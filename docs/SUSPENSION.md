# Suspension types

A vehicle can give each axle a different kind of suspension: leaf springs, air bellows or a
progressive coil. This page is for vehicle modders.

OMSI 2 has one kind: a coil spring with a damper, read from each axle's `achse_feder`,
`achse_daempfer` and `achse_maxforce`. openOMSI keeps exactly that for every axle without a
`[suspension]` block. OMSI 2 skips the block, so the axle stays a coil strut there.

## Example

A bus with air suspension at the front and leaf springs at the rear. Add to the `.bus`:

```text
[suspension]
axle 0
type air

[suspension]
axle 1
type leaf
friction 3000
```

## Keys

Each line of the block is `key value`. Text after `//` is a comment.

| Key | Meaning | Default |
|---|---|---|
| `axle` | Axle index in the order of the `[newachse]` blocks, 0 = first | All axles |
| `type` | `coil`, `progressive`, `leaf` or `air` | `coil` |
| `friction` | Dry friction of the leaves, in N (leaf only) | 1500 |
| `progression` | Extra stiffness at 10 cm of compression, as a fraction of the spring rate | Depends on the type |
| `level_time` | Time constant of the levelling valve, in s (air only, 0.2-120) | 4 |

- The last block that names an axle wins.
- A block without `axle` is the default for every axle no other block names.
- The spring rate (`achse_feder`), the damper and the maximum force stay those of the axle. The
  type only changes how they act.
- `kind` is accepted instead of `type`. An unknown type is a coil.

## Types

| Type | Also accepted | Behaviour | Default `progression` |
|---|---|---|---|
| `coil` | `spring`, `steel` | OMSI 2's linear strut, unchanged | 0 |
| `progressive` | | The spring stiffens with compression | 0.5 |
| `leaf` | `leaf_spring`, `ressort` | Stiffens, and the leaves add dry friction to the damper | 0.8 |
| `air` | `airbag`, `bellows`, `pneumatic` | Air bellows with a levelling valve | 0.35 |

### Leaf springs

The dry friction of the leaves damps even small movements. A leaf-sprung axle does not rock back
and forth on a smooth road.

### Air suspension

The levelling valve holds the empty vehicle's ride height whatever the load. It fills or bleeds
the bellows with the time constant `level_time`, so bumps pass by too fast for it while loading
is compensated. The bellows stiffen with compression.

Scripts still scale the spring rate with `Axle_Springfactor_*`, for kneeling and raising.

## Body damping

OMSI 2 damps every body's pitch and roll a little more than its dampers do. A bus whose file
dampers alone would let it rock settles because of that. openOMSI keeps it:

- In OMSI 2's model the body's turning is damped as in OMSI 2.
- With **Realistic road physics** the same damping acts against the road under the wheels. A
  rocking bus settles as in OMSI 2, and a bus follows a kerb under one side or the start of a
  grade instead of hanging back from it and swinging after it.

Without a keyword the realistic model therefore adds OMSI 2's damping to the vehicle's own dampers,
as a damper against the road. Most OMSI 2 buses need it: their `achse_daempfer` alone give them
about a tenth of critical damping (a ζ of 0.07 to 0.16) and they would rock on.

A vehicle whose own dampers (`achse_daempfer`, the `[suspension]` types) already give it the full
damping of a real bus, a ζ of about 0.2 to 0.3, should turn the extra damping off. Add to the
`.bus`:

```text
[body_damping_off]
```

With Realistic road physics the body is then damped by its own dampers alone. In OMSI 2's model
the keyword changes nothing, and OMSI 2 skips it.
