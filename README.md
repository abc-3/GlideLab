# GlideLab

GlideLab is a desktop workshop and flight simulator for real model gliders. You design a glider from real materials, fly it in a physics simulation, and export the templates and build sheet to make it. After building, you type your real measured weights back in, so the simulator matches the model on your workbench.

GlideLab brings a balsa Space Shuttle orbiter and a 747 carrier glider together in a hands-on design workflow. Both gliders, their magnetic connection and a spring-loaded release trigger are included as ready-to-fly designs.

![Workshop](docs/img/workshop.png)

The simulation engine and command-line tools are C11. The desktop application uses raylib for GPU-rendered graphics, windowing and input; the headless and CLI tools retain the software renderer.

---

## Requirements and quick start

The project uses a C11 compiler, `make`, `libm` and pthreads. Building the desktop application also requires raylib 6.x and `pkg-config`. On macOS with Homebrew:

```sh
brew install raylib pkgconf
```

On Debian or Ubuntu, install the development packages with:

```sh
sudo apt install build-essential pkg-config libraylib-dev
```

Build the desktop application and CLI, then launch the default 747 + orbiter design:

```sh
make
./gliderlab
```

Open another design with `./gliderlab designs/kids_glider.glider`. To build the CLI without the desktop dependencies, use `make cli`. Run the engine test suite with `make test`.

Press **F1** in the app for help.

## The workflow

| Step | Where | What happens |
|---|---|---|
| 1. Design | **Workshop** (F2) | Add wings, stabilisers, fins, fuselages, ballast and triggers. Choose a material, stock thickness, airfoil, edge finish, glue, joint style, paint and magnets for every part. |
| 2. Check | Analysis panel | See mass, balance point, neutral point, trim speed, glide ratio, speed polar, stability modes, the strength of every joint, wing flex and the magnet release speed. **Balance & trim** sets ballast and stab incidence for you. |
| 3. Fly | **Flight test** (F3) | Launch by hand, catapult, high-start or drop, in a field, a school gym or on a hill, with wind, gusts and thermals. Follow either glider or automatically frame both after separation; chase, observer, orbit and map views are available. Joints can break, magnets release, pieces tumble and gliders can collide. |
| 4. Score | Flight test / **Flight log** (F4) | Challenges from the conversation: longest distance, longest airtime, precision landing and carrier release. Every flight can be logged and exported as CSV. |
| 5. Build | **Build plans** (F5) | Export 1:1 SVG templates, a Markdown build sheet and STL files for printed parts. |
| 6. Calibrate | Workshop | Weigh each finished part and enter *Measured mass*. Measure the magnet pull with a kitchen scale and enter *Measured pull*. The simulation now uses your real model. |

## How the conversation maps onto the app

| In the conversation | In GlideLab |
|---|---|
| Balsa orbiter with a delta wing, dihedral and a vertical stabiliser | *NASA Orbiter (balsa)* preset: double-delta sheet wing, profile fuselage traced from the real orbiter, reflexed elevons |
| "Dimensions that optimise the glider for distance", 12–24 in span, tail area 20–25 %, fin 20–30 % of fuselage length, CG at 25–30 % chord, 1/16–1/8 in wing sheet | *Checks* tab tests every guideline; the speed polar shows best glide speed; **Balance & trim** |
| Kid-friendly build with pre-cut parts, slots and tabs, PVA, sandpaper and clay | *Kids' first glider* preset with slot joints, white PVA and a clay nose; the adhesive list flags kid-safe glues |
| Interchangeable parts and adjustment features (wing incidence, control-surface tabs, CG slot) | Planform templates; incidence; trim tabs with deflection and differential; movable ballast; *Duplicate* |
| Mini, standard and large sizes | *Scale (sizes)…* keeps sheet thicknesses at real stock sizes |
| 747 that carries the orbiter: more lift, stability, structural reinforcement | *747 Shuttle Carrier* preset with a cambered wing, 8° dihedral, large tail and hardwood cradle; joint loads show where it needs strength |
| "Exaggerated features": camber, thickness, wing area, dihedral, undercamber | Airfoil types (flat, cambered plate, flat-bottom, symmetric, undercambered, reflex) with a low-Reynolds-number model that shows their real trade-offs |
| Is balsa optimal? Cedar instead? | Material database (balsa grades, cedar, basswood, spruce, ply, papers, foams, PLA/LW-PLA/PETG/ABS, carbon, bamboo…); *NASA Orbiter (cedar)* preset; oily-cedar glue derating |
| Neodymium magnets that hold the orbiter, then release | Magnetic joint: magnet grade and size, pairs, spacing, cover thickness, steel counterpart, friction, cradle pegs; physics-based pull-versus-gap model |
| Release by airflow at a certain speed or manoeuvre; aerofoil trigger, pivot and spring; timed or manual release; dual trigger for redundancy | Release mechanisms: magnets only, airflow trigger (direct lever or latch + kicker), timer kicker, radio servo (**R** key), lock + timer + trigger |
| "How do you calculate the strength of the magnets?" F = ½ρV²ACl, plus calibration with a fan | *Release* tab: the formula with your numbers, the trip speed, the bench-calibration weight, and a load-versus-airspeed chart |
| Test each glider alone, then together | "Fly: 747 only / Orbiter only / Everything" and "Analyse: group" selectors; *Import glider…* combines separately built designs |
| Launcher, ramp or catapult; flight log; competitions | Hand, catapult (real rubber band sizes), high-start and drop launches; flight log; challenges with scoring |

## Presets (`designs/`)

| File | What it shows |
|---|---|
| `orbiter_balsa.glider` | Space Shuttle orbiter at 1:78, 10 g, trims at 5.5 m/s, glide ratio 3.6 (deltas are not efficient gliders, as the conversation warns) |
| `carrier747_balsa.glider` | 747 Shuttle Carrier at 1:78, 79 cm span, with the magnet cradle |
| `stack_747_orbiter.glider` | Both gliders mated on two pairs of 3/16 × 1/16 in N42 magnets; a timer kicker releases the orbiter 2 s after tow release |
| `stack_747_orbiter_trigger.glider` | Same stack with the conversation's spring-loaded airfoil trigger (latch + kicker), which trips at about 6.4 m/s |
| `kids_glider.glider` | Simple balsa glider with slots, PVA and clay |
| `orbiter_cedar.glider` | The orbiter in cedar: about twice the weight, flies faster, glue bonds derated |
| `paper_dart.glider` | Construction-paper dart with folded double-layer wing, paper clips and up-elevator |
| `printed_lwpla.glider` | 3D-printed LW-PLA wing and pod, CA glue, exports STL |
| `foam_carbon.glider` | Depron on a carbon boom with foam-safe CA; switch to regular CA to see the warning |

Both stacks release cleanly in 11 of 12 calm, randomly gusted high-start flights; the test suite checks this. In a 2.5 m/s gusty breeze the airflow trigger becomes unreliable: gusts trip it early or not at all. That is the conversation's advice to "test under controlled conditions", demonstrated.

## Command-line tool

`gliderlab-cli` uses the same engine without a display:

```sh
./gliderlab-cli presets
./gliderlab-cli analyze designs/orbiter_balsa.glider            # trim, margins, modes, joints, magnets
./gliderlab-cli analyze designs/stack_747_orbiter.glider --group 747
./gliderlab-cli fly designs/stack_747_orbiter_trigger.glider --launch highstart --hs-pull 2.4 --csv flight.csv
./gliderlab-cli fly designs/kids_glider.glider --launch catapult --stretch 0.15 --bank 45 --venue gym
./gliderlab-cli autotrim designs/kids_glider.glider trimmed.glider   # balance & trim assistant
./gliderlab-cli plans designs/printed_lwpla.glider out/              # SVG + build sheet + STL
./gliderlab-cli render designs/orbiter_balsa.glider preview.ppm     # software-rendered preview
./gliderlab-cli bench designs/stack_747_orbiter.glider              # physics throughput
```

Common options: `--launch hand|catapult|highstart|drop`, `--speed`, `--angle`, `--bank`, `--height`, `--band b16|b33|b64|b107`, `--strands`, `--stretch` (m), `--hs-pull` (N), `--wind`, `--wind-from`, `--turb`, `--thermal 1`, `--venue field|gym|hill`, `--seed`, `--group`.

## Architecture

```
src/core      gmath.h (vectors, quaternions), linalg.c (eigenvalues and eigenvectors)
src/engine    materials   real material, adhesive, magnet, ballast and rubber data
              design      data model and the .glider text format, templates
              geometry    surfaces, airfoils and bodies (shared by physics, rendering and plans)
              airfoil     low-Re section model, finite-wing corrections, vortex lift
              magnet      surface-charge magnet model (elliptic-integral kernel, cached tables)
              assembly    design -> parts, strips, fuselage stations, joints and capacities
              sim         6-DOF multi-body world: aero, wakes, contacts, launchers,
                          Newton-Euler joint loads, break-up, recording
              analysis    trim, neutral point, polar, dynamic modes, structure, release,
                          balance & trim assistant
              export      SVG templates, build sheet, STL
              flightlog   challenges, log, CSV
src/render    raster      drawing primitives and CPU depth/pick-ID buffers; raylib GPU path on desktop
              font        DejaVu Sans bitmap atlas (GPU-textured on desktop)
              mesh/scene  meshes from geometry, sky/ground/gym, shadows, trails
              ui          immediate-mode widgets
src/platform  platform_raylib.c (desktop) and platform_headless.c (scripted, for tests)
src/app       workshop, flight test, panels, application shell, CLI
```

More detail:
- [docs/PHYSICS.md](docs/PHYSICS.md): models, assumptions and validation
- [docs/BUILDING.md](docs/BUILDING.md): from simulation to a real glider, including the magnet release
- [docs/FILE_FORMAT.md](docs/FILE_FORMAT.md): `.glider` and `materials.txt` formats

### Performance

Physics runs at a fixed **2 kHz** step with semi-implicit integration. It is deterministic (identical reruns are bit-identical) and allocation-free during stepping. On the development VM, the full 747 + orbiter stack costs about 45 µs per step, roughly 10× faster than real time on one core. Analysis runs on a background thread, so the UI stays responsive while you drag values. The renderer spreads the sky and ground pass over 4 threads.

### Porting

The engine and CLI can be built without raylib; the interactive desktop target uses the raylib GPU backend. To capture a desktop-rendered image after startup:

```sh
GLIDERLAB_SCREENSHOT=docs/img/workshop.png ./gliderlab
```

The headless backend remains available for scripted UI checks and software-rendered captures:

```sh
make gliderlab-headless
GLIDERLAB_SCRIPT="wait 30; shot workshop.ppm; key f3; key space; wait 240; shot flight.ppm; quit" ./gliderlab-headless
```

A new platform backend can implement the small interface in `src/platform/platform.h`.

## Accuracy and limits

GlideLab aims to be *right about trends and in the right ballpark for numbers*. It is not a CFD code. Before you trust a prediction with a precious model:

- Balsa density varies by two to one between sheets. Weigh your parts and enter the measured masses; this is the single biggest accuracy improvement.
- Airfoil and finite-wing aerodynamics use empirical low-Reynolds-number fits plus strip theory with lifting-line corrections. Expect about 10–20 % error on glide ratio and sink rate.
- The magnet model is ideal-magnet physics: ±15 % against catalogue pull forces. Use *Measured pull*.
- Joint strength uses typical material and glue values and a standard interaction criterion. Real joints vary with glue coverage and workmanship, so treat "breaks at 6 g" as "might break at 4–8 g".
- Not modelled: flutter, aeroelastic twist, propwash, humidity, and warps (you can emulate a warp with twist).

## License

MIT, like the rest of this repository. The embedded font bitmaps are generated from DejaVu Sans, which is under a permissive Bitstream Vera-derived licence.
