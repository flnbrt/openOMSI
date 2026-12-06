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
| `spring_track` | Distance between the left and right spring, in m | Not set |
| `damper_track` | Distance between the left and right damper, in m | Not set |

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

## Where the springs and dampers sit

OMSI 2 measures each strut's travel where the tyres stand, halfway between `achse_minwidth` and
`achse_maxwidth`, but turns the body with its force at `achse_maxwidth` / 2, and its damper
reads the body's speed out there too. A real bus has its springs and dampers elsewhere: on a
rigid axle the air bellows sit well inside the tyres. With the widths a bus file sets for its
tyres, the body rolls on stiffer springs and is damped more in roll than the real bus.

An axle can say where its springs and dampers are:

```text
[suspension]
axle 0
spring_track 1.31
damper_track 1.14

[suspension]
axle 1
spring_track 1.52
damper_track 1.94
```

The axle then works as one rigid beam between its two tyres:

- The springs roll the body as a pair at their own spacing, and the dampers damp its roll at
  theirs. The ride height, the bounce and the pitch stay the same.
- The forces reach the road through the tyres, so the tyre loads carry the same roll moment.
- A tyre only pushes. When the beam would pull one up from the road, the beam turns about the
  other tyre and the lifted wheel hangs on it.

Notes:

- The setting is opt-in, and an axle without the keys keeps OMSI 2's strut. openOMSI has no
  anti-roll bar and rolls the whole body about the road instead of about a roll axis, so real
  spring tracks alone let a bus roll more than the real one.
- A key left out keeps OMSI 2's roll for its part.
- `achse_daempfer` stays the damper rate along the vertical. A damper leaning at an angle θ
  gives c cos² θ of its own rate c: 0.98 at 8°, 0.93 at 15°.
- Put all the keys of an axle in one block. The last block that names an axle wins, so a
  second block would drop the first block's `type`.
- An independent front suspension has no beam: leave the keys out, or set the tracks of a
  rigid axle that rolls the same.
- The keys work with Realistic road physics on and off. OMSI 2 skips the block.
- Scripts still read `Axle_Suspension_*` as the travel where the tyre stands, as in OMSI 2.
  A script that models the bellows itself takes their travel as
  t_mean + (`spring_track` / tyre track) (t − t_mean), where t is a side's
  `Axle_Suspension_*` and t_mean the mean of the two sides.

The examples are the spacings on ZF's drawings of its RL 75 A front axle and AV 133 drive
axle (ZF TU Product Overview 2020 p. 4 and 7). The roll stiffness of a spring pair is the
spring rate times the square of half its spacing (Fancher et al. 1986, UMTRI-86-12 p. 59).
