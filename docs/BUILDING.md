# From the simulator to a real glider

GliderLab is built for a loop: **design → simulate → build → measure → re-simulate → fly**. This guide walks through the loop and ends with the magnetic 747 + orbiter release, which is the hardest part of the original conversation.

## 1. Design with buildable choices

- **Material and stock.** Pick a material (balsa light/medium/hard, cedar, basswood, spruce, plywood, construction paper, copy paper, cardstock, Depron, EPS, foam board, PLA, LW-PLA, PETG, ABS, carbon rod, bamboo), then a **stock thickness**. The thickness list only offers sizes you can buy, such as 1/32, 1/16, 3/32 and 1/8 in balsa, or 0.25 mm paper layers. *Scale (sizes)…* deliberately keeps thicknesses at stock sizes.
- **Edges.** "Square (as cut)", "Rounded" and "Sanded to airfoil" change both weight and drag. The conversation's advice to "sand the edges" and sand surfaces "extra smooth" shows up directly in the glide ratio.
- **Glue.** Every joint names its adhesive. GliderLab warns when a glue cannot work:
  - regular CA dissolves EPS and Depron
  - PVA does not bond printed plastic
  - cedar's natural oils weaken PVA and aliphatic bonds unless the wood is sealed (the conversation's point)
  - a glue stick only works on paper
- **Joint style.** Butt, saddle, slot, lap or fold. A wing through a slot is far stronger than one glued on edge; a folded paper dart is one continuous sheet.
- **Paint.** Paint and decals add weight per square metre, as the conversation warns ("these additions might affect flight dynamics").

## 2. Check before you cut

Look at the analysis panel:

- **Summary**: mass, balance point, trim speed and glide ratio. Press **Balance & trim** to get the ballast and stab incidence (or elevon reflex) for a safe static margin and a glide just faster than the best glide angle.
- **Structure**: which joint is weakest, at what g it breaks, and whether the launch you picked will break it. Catapults easily reach 100–200 g.
- **Checks**: the conversation's rules of thumb (span, tail area, fin height, CG position, sheet thickness), each marked as met or not.

## 3. Export the plans

**Build plans → Export** writes these files to `plans/<design>/`:

- `*_templates.svg`: 1:1 outlines of every flat part. Print at **100 % / actual size** (no "fit to page") and check the 100 mm scale bar. Each template shows:
  - grain arrows (wing grain runs along the span)
  - dihedral breaks, with how many millimetres to block each tip up
  - hinge lines for scored control surfaces, with the deflection to set
  - wing and stab slots on fuselage profiles
  - magnet positions and the launch hook
  - the **balance point**
- `*_build_sheet.md`: predicted performance, cut list, stock to buy, weigh-in table, assembly order with glue and cure times, balancing and trimming steps, magnet calibration and launching.
- `*.stl`: one file per 3D-printed part. Mirrored wings get separate left and right files.
- The `.glider` file itself.

Cut the templates out and trace them onto the sheet with the grain arrow along the grain. As the conversation suggests, pre-cut parts and slots make the job child-friendly.

## 4. Weigh and feed back

Balsa density varies by about 2:1 between sheets labelled the same, so weighing is the most important step. Weigh each finished part on a 0.01 g scale and enter it in the part's **Measured mass**. The analysis updates the balance point, trim and strength for *your* parts, and the parts list shows measured parts in green.

Then balance the real glider: hold it on two fingertips at the balance mark and add or remove clay until it sits level.

## 5. Fly the way the simulator flies

Match the simulated launch:

- **Hand**: a gentle, level toss at about the trim speed shown.
- **Catapult**: same band size, stretch, angle and bank. Launch banked, or a glider trimmed for gliding will loop.
- **High-start**: rubber pull about 4–5 × the glider's weight.

If the real glider stalls or dives where the simulator does not, re-check the measured weights, the balance point and any warps. Change one thing at a time and log each flight, as the conversation recommends. The simulator's flight log works the same way.

## 6. The magnetic release: lessons from the numbers

The conversation proposes magnets that hold the orbiter during launch, then an airflow trigger that overcomes them at a set speed. Put real numbers on that and it becomes clear why the presets use a **latch and kicker**.

**How strong must the magnets be?**

- The orbiter weighs about 10 g, or 0.1 N.
- During a high-start tow the stack accelerates at about 4 g. The orbiter sits about 30 mm above its magnets, so the inertial pitch moment tries to peel it off the cradle.
- With two pairs of 3/16 × 1/16 in N42 magnets, 60 mm apart, behind about 1 mm of wood and paint, the model gives 1.9 N per pair (about 200 g-force), 3.9 N in total, and a peel capacity of about 0.12 N·m. That holds through the tow and gusts with margin.

See the Release tab: "pull vs gap" shows how fast the hold drops with every extra 0.5 mm of cover. That cover is the easiest tuning knob.

**Can a small airfoil trigger overpower 3.9 N?** The trigger in the preset has 17 cm² of area and Cl ≈ 0.5. At 6.4 m/s:

`F = ½ ρ V² A Cl = 0.5 × 1.2 × 6.4² × 0.0017 × 0.5 ≈ 0.021 N`

Even with a 10:1 lever that is only 0.2 N, about 5 % of what the magnets hold. So a trigger that pushes the magnets apart directly never releases, unless the magnets are so weak that a gust would lose the orbiter. You can try it: untick "Trips a latch that fires a kicker".

**What works: a speed-sensing latch.** The spring-loaded airfoil only has to beat its own small spring, 0.45 N·mm in the preset. When it trips, it frees a latch, and a pre-tensioned rubber band ("kicker") pushes the magnets apart with several newtons. The simulator models exactly that. The Release tab gives:

- the trip speed, from the conversation's formula with your numbers
- the **bench-calibration weight**: hang about 1.5 g (a small paper clip) at the trigger's centre of pressure, and it should just trip
- a load-versus-airspeed chart for the joint

Then do what the conversation suggests: confirm the trip speed in front of a fan or out of a car window with an airspeed meter.

**Other options in the app:**

- **Timer kicker**: a viscous timer or fuse started at tow release. Very reliable; the timer preset releases cleanly in 11 of 12 simulated flights.
- **Lock + timer + trigger**: the conversation's "dual-trigger" redundancy. A mechanical lock holds until the timer runs out, then the airflow trigger decides.
- **Radio servo**: press **R** in flight.
- **Magnets only**: the orbiter leaves only if aerodynamic or inertial loads beat the magnets, for example in a pull-up. With strong magnets that never happens; the Release tab predicts the speed at which it would.

**Clean separation.** The conversation asks that the orbiter "has a predictable trajectory away from the 747 to avoid collision". In the simulator:

- The orbiter flies in the carrier's downwash. Both wakes are modelled, and so are collisions.
- Set the orbiter's wing incidence about 1–2° higher than the carrier's, so it climbs away when freed.
- Put the cradle over the carrier's balance point. Otherwise the carrier's trim jumps when the orbiter leaves, and it stalls or dives.
- Watch the *Carrier release* challenge: it only scores flights where both gliders land intact without touching.
- Gusty weather makes an airspeed trigger unreliable. Test in calm air first, as the conversation says.

## 7. Safety

- Neodymium magnets snap together hard: they pinch fingers, chip, and are dangerous if swallowed. Keep them away from small children.
- CA glue and hobby knives are adult jobs. The kids' preset uses white PVA, pre-cut parts and sandpaper.
- Fly in open spaces, away from people, roads and power lines. Catapult gliders are fast.
