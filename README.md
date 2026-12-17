# ribbonroute

A small bus router in C++17 for multi-layer track grids with obstacles and per-layer spacing rules.
It moves every bit of a bus as one ribbon, so all bits take the same layers and the same turns.
All designs are simulated: they come from a seeded generator, not from a real chip or a process kit.

| Each bit on its own | One ribbon per bus |
|---|---|
| ![Per-bit routing of design 2](results/seed2-per-bit.svg) | ![Ribbon routing of design 2](results/seed2-ribbon.svg) |

The same generated design (seed 2), 8 buses of 4 bits. Both modes route all 8 buses. On the left the
bits of 5 buses take different shapes; on the right none do.

## The problem and the fix

Buses are usually matched: every bit should see the same layers, turns and vias. Routing each bit
on its own with A* finds short, legal paths, but nothing ties the bits together. One bit slips past
an obstacle, its neighbour goes around, and the bus no longer has one shape.

Here the search state is the whole ribbon. A step is allowed only if it is legal for every bit, and
a bend or via moves all bits at once. A matching shape is a property of the search, not a clean-up.

30 generated designs (64x64 grid, 4 layers, 8 buses of 4 bits each), seeds 1-30:

| | per-bit A* | ribbon A* |
|---|---:|---:|
| buses with a topology break | 196 of 240 | 0 |
| designs with a topology break | 30 of 30 | 0 |
| buses fully routed | 240 of 240 | 230 of 240 |
| designs fully routed | 30 of 30 | 22 of 30 |
| wirelength, 22 designs both completed | 40,242 | 41,552 (+3.3%) |
| vias, same 22 designs | 1,748 | 2,704 (+55%) |
| rule violations found by the checker | 0 | 0 |

The ribbon is not free: 10 buses stay unrouted, and it uses more vias. A "break" is strict: any
difference in the sequence of layers and directions between bits counts, even one extra jog.

The second problem was runtime. Every step asks "is anything too close here?". With a linear scan
over the layer's shapes, about 95% of profile samples were in that query (`results/profile.txt`).
Per-track sorted intervals answer the same question from the few tracks that matter:

| 256x256, 30 buses, 600 obstacles, 38.8M queries | time |
|---|---:|
| linear scan | 36.76 s |
| interval index | 1.88 s (19.6x faster) |

Both runs produce identical routes: 29 of 30 buses, one reported unrouted. Numbers are from
`./build/rr_experiment` on an Apple M2 laptop, single run, saved in `results/experiment.txt`.

## How it works

- **Grid.** Even layers run horizontally, odd layers vertically. Each layer has a minimum
  centre distance between different nets, applied across tracks and end to end.
- **Ribbon.** Pins of a bus line up in a column. After the first turn, bit `i` is bit 0's path
  shifted by a fixed diagonal offset, so one reference position and layer describe all bits. The
  first and last runs join that diagonal to the pin column and must be long enough that no bit
  doubles back.
- **Self-conflicts.** A ribbon that jogs by less than its own width can short against itself. The
  search state does not remember the path, so this is checked afterwards; the turns involved are
  banned and the search repeats, up to 60 times.
- **Rip-up and reroute.** Buses may overlap at first, at a price that grows each round. Cells that
  stay contested collect history cost. After at most 25 rounds, any bus still in conflict is
  dropped, then retried with all other routes as walls. What still fails is reported unrouted.
- **Checker.** `src/checker.cpp` paints finished paths onto a raster and looks for shorts, spacing
  errors, open nets, wrong-direction wires and topology breaks. It uses none of the router's
  geometry code, so a shared bug cannot hide an error.

## Run it

Needs CMake 3.20+ and a C++17 compiler.

```
cmake -S . -B build
cmake --build build -j
./build/ribbonroute --seed 3 --mode ribbon --svg out.svg
./build/ribbonroute --seed 3 --mode per-bit
./build/rr_experiment            # full tables, about 45 s
./build/rr_experiment --check    # smaller version, fails if the conclusions do not hold
```

`--index linear` selects the slow index. Exit code 2 means some buses were not routed.

## Tests

```
ctest --test-dir build --output-on-failure
```

- Random inserts, erases and queries: both indexes must give the same answer every time.
- 40 random designs in both modes: always legal according to the checker, ribbons never split.
- A fixed design where per-bit routing splits a bus and ribbon routing does not.
- Negotiated rerouting must route more buses than a single greedy pass.
- The checker is tested on hand-made shorts, spacing errors and open nets.

CI runs the tests in a release build and again with AddressSanitizer and UBSan.

## Design choices

- **One pitch for all layers**, the largest separation. This keeps the ribbon rigid across vias but
  wastes tracks on fine layers.
- **Fixed diagonal direction per path.** Both directions are tried, but a path cannot switch midway.
  This keeps the state small and makes bits exact copies; some crowded designs need the switch.
- **Intervals, not a bitmap.** On a grid this small a per-cell occupancy map would also be fast.
  Intervals store long wires once and do not depend on grid resolution.
- **Sorted vectors, not a balanced tree.** Tracks hold few shapes, and a running maximum end
  position lets the query stop early even when spans overlap.

## What this does not do

- No KLayout integration and no GDS or OASIS output; pictures are SVG.
- No Tcl front end, and no design file input: designs come from the generator or the C++ API.
- Profiling used macOS `sample`, not Linux `perf`.
- No wire widths, via enclosures, timing, length matching or real foundry rules.
- Not tested on production layouts or compared with a commercial router.
