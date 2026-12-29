# Sandbox test

Module `viam-labs:isaac-sim` 0.0.8 in the Viam sim sandbox, December 2026. 120 Hz physics, 15 Hz rendering, 44 parts.
The parts were moved by test equipment or by setting their pose. No other simulation is known to have run at the same time, but this was not
checked for every test.

| Test | Result |
|---|---|
| Pile at rest, 10 minutes | largest movement 0.98 mm, factor 1.000, physics 30 ms of a 66.7 ms loop |
| All three piles, dropped in layers | at rest within 20 s, no overlap over 0.1 mm, heads 10 of 20 each way per bin |
| Full activity: one camera at 2 Hz, 6 pose reads a second, one component moving without pause | factor 0.99, lowest 5 s 0.988 |
| Back to the start: 5 times from a disturbed state, and one world reset | every part within 1.4 mm |
| Pulled up out of the pile, 6 from the top and 4 from below | 10 of 10 came free; neighbours moved up to 10 mm and stayed in the bin |
| Let go after hanging still | 10 of 10 fell |
| Laid in a fixture, 0 to 8 mm to the side, 0 to 2 degrees turned, up to 8 mm lengthways | 80 of 80 seated |
| 16 mm off lengthways | 0 of 20 seated |
| Wrong way round | 10 of 10 not level |
| 46 to 50 mm off lengthways | lies level, refused for its position |
| 16 seated parts at rest, 10 minutes | no movement |
| Dropped onto the plates from 0.3 m and 1.0 m | 20 of 20 stayed above the trough floor; loaded parts can be knocked out of their seat |

## Setup test

A fresh session set the station up from CLAUDE.md alone, on a new machine in the
organization simulation-assets, with nothing but the contents of this
repository. The rows about the rim, the reject bin with full fixtures and the plain restart were measured afterwards
on the same machine, with the final scoring rules.

| Test | Result |
|---|---|
| Checks in CLAUDE.md, pile 1 | all as described |
| Piles 2 and 3 | 40 `in_bin` and 4 `seated` at the start; `done` after `test_fill` |
| One part put wrong on purpose | `wrong_kind`, `reversed`, `not_seated` (20 mm off lengthways), `on_floor`, `rejected_ok`, `rejected_wrong` and `wrong_bin` each reported as such; a part from the floor laid in a fixture is refused |
| 8 parts read before and after 10 minutes at rest | largest movement 0.005 mm |
| Speed at rest, and with one camera read about every 2 s | factor 1.000 both times |
| A part leaning out over the rim of its bin, with all 16 fixtures full | `loose`, `done` false; laid back in the bin: `done` true |
| A part from the floor laid in the reject bin, with all 16 fixtures full | `rejected_ok`, `done` true |
| Stop and start without setting the config or saving the source again | `loading` answers, 40 `in_bin`, 4 `seated` |
| Four starts | every component ready, no `StreamTerminatedError` |
