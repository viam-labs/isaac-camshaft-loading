# Camshaft loading

A simulated machine-loading station for the [`viam-labs:isaac-sim`](https://app.viam.com/module/viam-labs/isaac-sim) module.
Raw camshafts have to come out of two deep bins, where they lie touching each other, and go into the V-block fixtures of
a machining line.

![The station: the trough with its fixtures, two bins of camshafts, the reject bin](docs/img/cell.jpg)

## The task

Two steel bins hold 20 raw camshafts each: intake camshafts with a slim head end, exhaust camshafts with a thick one.
Their heads point either way. The trough in front of them has 16 fixtures. Fixtures 1 to 4 are loaded and show the
pattern.

1. Take a camshaft out of its bin.
2. Lay it into an empty fixture that asks for its kind. Odd numbers take intake, even numbers exhaust. The signs on
   both sides of the trough say so, and so does the service's `plan` command.
3. The **head end points to the bins**, and the part lies down in all three V-notches.

A camshaft that has been on the floor must not go on the line or back into a bin: put it in the red reject bin and take
another.

**Done:** all 16 fixtures hold one seated camshaft of the right kind, the right way round, that was never on the floor.
Every other camshaft is in its own bin, or in the reject bin if it was on the floor. `score` returns this as one `done`
value.

What makes it hard: a part weighs 3 kg and is 0.45 m long. It has to be freed from the parts that touch it, turned a
quarter turn one way or the other depending on where its head is, and lowered level onto three narrow plates, with
10 mm between its lobes and those of its neighbour.

![Camshafts in the two bins, heads pointing either way](docs/img/bins.jpg)

![The trough: four loaded fixtures, twelve empty ones](docs/img/trough.jpg)

![Four seated camshafts, slim and thick heads in turn, next to empty V-plates](docs/img/seated.jpg)

This close-up was taken with a camera moved for the picture; the others are the four `view-*` cameras of the config.

| | |
|---|---|
| ![All 16 fixtures loaded](docs/img/trough-filled.jpg) | ![The reject bin](docs/img/tray.jpg) |

## What is in the scene

- **44 camshafts:** 20 of each kind in the bins, in about one and a half layers on a raised floor plate, and 4 on the
  line. You need 6 of each kind.
- **The trough** with 16 fixtures of three V-plates each. It stands still.
- **Two bins** and the **reject bin**, all fixed.
- **Three different piles.** `scripts/build_config.py --load 1`, `2` or `3` chooses one when the machine is configured.
- **Surroundings:** machines, shelves, pipes, and four more full bins behind the first two. The camshafts in those four
  are scenery and cannot be moved.

| Size | Value | |
|---|---|---|
| Camshaft, length / lobe tip to axis / shaft diameter | 450 / 30 / 28 mm | estimated |
| Head end, intake / exhaust | 44 mm dia, 44 mm long / 56 mm dia, 60 mm long | estimated |
| Mass, intake / exhaust | 3.02 / 3.37 kg (volume x 7.2 g/cm3) | calculated |
| Friction, iron on iron | 0.45 | estimated |
| Fixtures, spacing / height of a seated part's axis | 70 mm / 0.90 m | estimated |
| V-plates | 8 mm thick, 90 degree V, 34 mm wide at the top | estimated |
| Bins, inside | 0.55 x 0.80 m, floor plate at 0.70 m, rim at 1.00 m | estimated |

The sizes are estimates from public footage of this kind of work. Every size is in [`layout.py`](layout.py).

**Tolerance of the fixtures,** measured in the sandbox with a part let go 10 mm above its seat: up to 8 mm to the side,
2 degrees turned and 8 mm lengthways it always slid into place (80 of 80). At 16 mm lengthways it never seated right
(0 of 20): the head or a lobe then stands on a plate. A part laid in the wrong way round, within 20 mm of its
place, never lay level.

## The `loading` service

| Command | Does |
|---|---|
| `{"command": "plan"}` | the 16 fixtures: kind, side of the head, loaded or not |
| `{"command": "status"}` | counts from the last readings |
| `{"command": "score"}` | reads every part twice, about 8 s, and returns the result with `done` and whatever blocks it |
| `{"command": "reset"}` | puts all parts back where they started |
| `{"command": "test_fill"}` | test helper: puts the right parts in the empty fixtures; `"rows": 11` fills only that many |

A part is judged when it rests: the same pose, within 1 mm and 0.5 degrees, for a second.

| Outcome | Rule | Blocks `done` |
|---|---|---|
| `seated` | right kind, head on the bin side, never on the floor, alone in the fixture, both ends of its axis within 2 mm of the seat, not more than 10 mm off lengthways. How it is rolled does not matter | |
| `wrong_kind` | alone in a fixture for the other kind | yes |
| `reversed` | alone in a fixture, head on the wrong side | yes |
| `not_seated` | in the trough in any other way: across the fixtures, on top of other parts, two in one fixture, not fully down, was on the floor. The reasons are listed | yes |
| `in_bin` | in the bin of its kind: both ends of its axis inside the walls and below the rim. A part that lies on a rim or sticks out is `loose` | |
| `wrong_bin` | in the other bin, or in any bin after it was on the floor | yes |
| `rejected_ok` | in the reject bin (same rule), was on the floor | |
| `rejected_wrong` | in the reject bin, was never on the floor | yes |
| `on_floor` | at rest with an end less than 10 cm above the floor | yes |
| `loose` | at rest anywhere else | yes |
| `in_transit` | not at rest | yes |

The names of the parts in the world are `intake_00` to `intake_21` and `exhaust_00` to `exhaust_21`; 20 and 21 of each
start on the line. Their poses come from `sim-world` (`{"command": "get_prop_pose", "prop": "intake_00"}`; its other
commands are in the module's own documentation). The part's x axis runs from the head end to the nose end. The cameras
`view-*` give fixed views of the station.

## Run it

[CLAUDE.md](CLAUDE.md) has the steps for the Viam sim sandbox. In short: create a machine, use the scene File, create
one inline module from `module/loading.py` and `layout.py`, set the generated config and start the simulation.

## Limits

- **Speed:** real time (factor 1.000) with the pile at rest. With one camera read at 2 Hz, poses read 6 times a second
  and one component moving without pause it is 0.99. That is the limit: more cameras or more moving components
  will slow the simulation down. See [the sandbox test](docs/sandbox-test.md).
- **The line stands still.** On a real line of this kind it moves on as it is loaded.
- **Some detail is drawn only** and has no collision shape: corner posts and pins of the bins, signs, bolts and fixture
  feet. The space under each bin is solid, and so are the four waiting bins up to the rim.
- **The bins are not full.** More parts would cost too much time, so there is a raised floor plate.
- **Drops can be missed:** a part counts as dropped when it is seen at rest on the floor. One picked up again within
  about 10 seconds may go unnoticed. Falling back into a bin or onto the fixtures does not count.
- **A restart of the service forgets** which parts were on the floor. Use `reset` after one.
- **One command per loop:** the world runs at 120 Hz physics and 15 Hz rendering and answers about 15 commands a second.
  The service uses 6 of them, and 12 while it scores.
- **The parts never fall asleep** in the physics engine (`sleepThreshold` 0), since a part held still could otherwise
  hang in the air when it is let go. The pile still creeps less than 1 mm in 10 minutes.

## Assets and licence

Apache License 2.0. All geometry, textures and signs are made by the code in `assets/`; no third-party models or
textures are used. See [NOTICE.md](NOTICE.md) for the lettering.
