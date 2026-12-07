# GliderLab physics

This document describes every model in the engine, the assumptions behind it and how it was checked. The code is in `src/engine`. Equation numbers refer to comments in the code where relevant.

## 1. Frames and units

| Frame | Axes | Units | Used by |
|---|---|---|---|
| Design | x aft from the datum (nose), y right, z up | mm, deg, g | `.glider` files, UI, plans |
| Assembly / body | x forward, y left, z up | m | physics; each rigid body uses its own CG as origin |
| World | X east, Y north, Z up | m | simulation, rendering |

Quaternions rotate body to world. Positive pitch is nose up, positive roll is right wing down, and positive yaw is counter-clockwise seen from above.

## 2. From design to physics (`assembly.c`)

**Parts.** A mirrored surface becomes **two rigid pieces**, left and right halves, joined by a *centre joint*, exactly as a real balsa wing is built. Fuselages, ballast and the glue and magnets at joints are separate pieces too.

**Mass properties** are integrated over each part's real geometry:

- *Sheet*: ρ·t·area, with edges thinner where they are sanded to an airfoil.
- *Folded paper*: grammage × layers.
- *Solid / carved*: ρ times the local airfoil thickness (NACA 4-digit distribution).
- *Built-up*: covering on both sides (doped tissue, Mylar…), ribs (rib stock × airfoil section area ÷ spacing), main spar, leading-edge and trailing-edge stock.
- *3D printed*: two skins of wall thickness plus infill × interior.
- *Bodies*: station-by-station cross-section (profile sheet, strip, solid/hollow/printed loft, rolled tube). Profile fuselages are corrected to the exact outline area (shoelace formula).
- *Paint and decals*: areal mass per side.
- *Glue*: cured film thickness × bond area × density, placed at the joint.
- *Magnets*: 7500 kg/m³ cylinders placed at their true positions, plus the epoxy that holds them.

A **measured mass** scales that part's mass and inertia to the scale reading.

## 3. Section aerodynamics (`airfoil.c`)

The model covers all angles, −180° to 180°, in one smooth closed form. Model gliders fly at chord Reynolds numbers of about 15,000–150,000, where "textbook" airfoils misbehave.

**Attached flow**

- Lift: `Cl = a_s (α − α0) + ΔCl_vortex`
  - `α0 = −2f·0.95` rad (thin-airfoil theory for parabolic camber f, slightly reduced)
  - flap: `Δα0 = −τ δ η` with `τ = 1 − (θ_h − sin θ_h)/π` and `cos θ_h = 2E − 1` (E = flap chord fraction); effectiveness η = 0.8, falling for |δ| > 15°
- Pitching moment: `Cm_c/4 = −π f · 0.75 − ½ sin θ_h (1 − cos θ_h) δ η`. Reflexed sections have Cm0 ≈ 0.
- Maximum lift: plates `0.75 + 9f`, rounded sections `0.90 + 8f + 2(t − 0.06)`, scaled by `(Re/10⁵)^0.08`. A square leading edge costs 10 %.
- Profile drag: `cd0 = 2 Cf FF + cd_TE + cd_rough + cd_LSB + cd_LE`
  - `Cf = 1.328/√Re`, laminar, blending to Prandtl–Schlichting above Re 3×10⁵
  - `FF = 1 + 2t + 60t⁴`
  - `cd_TE = 0.135 (h_TE/c)^{4/3} / √cd_skin` (Hoerner base drag). h_TE depends on the edge finish: square, rounded or sanded.
  - `cd_rough` grows with roughness / chord. Roughness is a material property: sanded balsa, layer lines, bead foam, paper.
  - `cd_LSB`: laminar-separation-bubble penalty for thick, smooth, round-nosed sections below a critical Re. The critical Re grows with √t and drops with roughness (roughness acts as a turbulator). Sheets and cambered plates do not suffer, which is why they beat "proper" airfoils on small models.
- Drag due to lift: a quadratic laminar-bucket term around `Cl_md = 0.1 + 8f`, plus induced drag. For sheet wings and slender deltas, induced drag blends between full leading-edge suction, `CL²/(πeAR)`, and no suction, `CL·tan α`. That captures the Polhamus suction analogy, and why paper darts and balsa deltas glide at only 4–5:1.

**Post-stall.** A flat plate of finite aspect ratio: `Cn = cd90 sin α` with `cd90 = 1.98 − 0.81(1 − e^{−20/AR})` (Hoerner: 1.17 at AR 5 up to 1.98 in 2D). The centre of pressure moves from ¼ to ½ chord at 90° and to ¾ chord when flying backwards. A logistic blend around the stall angle joins the two regimes.

**Finite wing.** The DATCOM lift slope `a3 = 2πA / (2 + √(A²(1+tan²Λ)/κ² + 4))` is applied per surface with an effective aspect ratio: end-plated fins use 1.55 × the geometric value, single surfaces on a body use 2 × (reflection plane). Slender sharp-edged deltas (leading-edge sweep > 45°) get Polhamus vortex lift `Kv sin²α cos α` and a delayed stall.

**Strip theory.** Each surface half is split into about 14 strips. Lift and pressure drag use the velocity normal to the strip's quarter-chord sweep line (simple sweep theory), with the section slope scaled so the strips reproduce the DATCOM slope. Skin friction uses the *whole* velocity along the surface, spanwise flow included. Sideslip on swept or dihedralled wings, roll damping and pitch damping all come out of the geometry with no stability derivatives assumed.

**Fuselages.** Station by station, using the Allen–Perkins model:

- skin friction plus nose pressure drag (nose bluntness 0 to 1)
- viscous cross-flow drag, Cdc 1.2–2.0 by cross-section shape
- slender-body potential normal force `ρ V_ax v_⊥ dS_a/dx` on the growing forebody only, which gives the destabilising Munk moment of long noses

## 4. Wakes and interference (`sim.c`)

Each surface half sheds one **horseshoe vortex**. It has a bound segment on the quarter-chord line, circulation `Γ = ΣL/(ρ V l⊥)`, and trailing legs 60 m downstream along the relative wind, with a 0.15-chord core. Induced velocities (Biot–Savart with core regularisation) act on the strips of **other** surfaces, so tails feel the wing downwash. They also act on other gliders: the orbiter flies in the carrier's upwash and downwash and has to climb out of the carrier's wake after release. Near the ground a mirror-image wake adds ground effect. The induced field updates at 250 Hz.

## 5. Rigid bodies and the joint tree

Each connected set of parts is a rigid body with 6 degrees of freedom, integrated with semi-implicit Euler at 2 kHz. For every body, each step:

1. Per-part forces and moments are accumulated: aerodynamics, gravity, contacts, launcher, magnets.
2. Body acceleration and angular acceleration are solved, including the gyroscopic term.
3. **Joint loads** are recovered by Newton–Euler over a spanning tree rooted at the fuselage. For each tree joint, the force the parent applies to the child side is `F_J = Σ (m_i a_i − F_i)`, and the moment about the joint is `M_J = Σ [(r_i − r_J) × (m_i a_i − F_i) + I_i α + ω × I_i ω − M_i]`, with `a_i = a + α × r_i + ω × (ω × r_i)`. Each load is split into tension, shear, two bending moments and torsion in the joint's own frame.
4. Each joint's utilisation is compared with its capacity (section 6), filtered over 1 ms to mimic material rate-sensitivity and remove single-step contact spikes. At U ≥ 1 the joint fails. The body splits, and every piece inherits the exact rigid-body velocity field (`v + ω × r`), so momentum is conserved (tested).

Redundant joints carry no computed load until a tree joint breaks and the tree is rebuilt.

## 6. Joint capacities

**Bonded joints** take their bond area from the joint style:

| Style | Bond area |
|---|---|
| butt | root chord × thickness |
| saddle | chord × fuselage width |
| slot | mechanical bearing, × 2.5 |
| lap | overlap; peel is weak (× 0.3) |

Strength is the weaker of the adhesive and the substrate. Adhesive strength is tensile or shear × compatibility: regular CA on foam scores 0 (it melts it), PVA on PLA 0.1, oily cedar 0.7. The substrate limit is cross-grain tension and shear of both parts. A surface's own root-section bending strength (MOR × section modulus) caps the bending capacity.

The capacities are:

- tension `σA`
- shear `τA`
- bending `σLW²/6` and `σWL²/6`
- in-plane torsion `τA(L²+W²)/(6·max(L,W))`

Failure uses a Norris / Tsai–Hill style interaction: normal terms (T, M_l, M_w) add linearly, shear terms (S, M_t) add linearly, and the two combine quadratically. During ground contact, brittle glues (CA) lose up to 40 % of their strength.

**Wing centre joints** depend on the build:

| Build | Capacity |
|---|---|
| butt (end grain) | min(0.5 × glue, section) |
| plywood brace | 0.55 × section strength |
| tape wrap | 0.70 × section strength |
| one piece / cracked-and-bent | 1.0 × section strength |

Section strength is MOR × section modulus: `ct²/6` for sheet, `0.1ct²` for a solid section, a thin-wall box for printed wings (across-layer strength), and the spar for built-up wings.

**Fold joints** (same sheet creased) take their strength from the paper or sheet itself. **Ballast** is pressed over half its surface, clay tack is 0.02 MPa, a tape wrap holds at least 8 N, and a paper clip's grip is 2.5 N.

**Magnetic joints:**

| Load | Capacity |
|---|---|
| tension | pairs × F(gap) |
| pitch peel (about the lateral axis) | pull × max(R, spacing/2) |
| roll peel | pull × R |
| sliding | μ(pull − T) + cradle-peg shear |

A release mechanism adds its push to the tension. After release, residual magnet attraction between the separated bodies is still applied, and the kicker keeps pushing through a 4 mm stroke.

## 7. Magnets (`magnet.c`)

Each axially magnetised cylinder is modelled as two uniformly charged discs with σ = ±Br/μ0. The attraction between two magnets is

`F = (Br²/4πμ0)[I(g) − 2I(g+h) + I(g+2h)]`,  `I(d) = ∫∫ d/|r|³ dA₁dA₂`.

The azimuthal integral is done in closed form, `∫₀^{2π}(a − b cos φ)^{−3/2} dφ = 4E(m)/((a−b)√(a+b))` with complete elliptic E computed by AGM. A tangent substitution `r₂ = r₁ + d tan θ` removes the near-contact Lorentzian peak, and both remaining integrals use 32-point Gauss–Legendre quadrature. Results are cached as a log-spaced table from 0.04 to 60 mm, with a dipole tail beyond. A steel counterpart uses the image method (magnet versus its image at twice the gap), derated for thin steel by `1 − e^{−t/(0.12D)}`. Nickel plating and surface contact are represented by a minimum 0.04 mm gap.

Checks:

- The far field matches the dipole formula within 5 % at 25 mm.
- A 1/2 × 1/8 in N42 magnet on thick steel gives 3.1 kgf, against a catalogue ≈3.4 kgf (about −10 %).
- A 1/4 × 1/8 in N42 pair at contact gives 12.6 N.

## 8. Contacts, collisions and environment

**Ground, walls and ceiling.** Penalty springs and dampers act on collision spheres placed along leading and trailing edges, tips, fuselage outlines and ballast. Stiffness uses the **effective mass at the contact point**, `m_eff = 1/(1/m + (r×n)ᵀI⁻¹(r×n))`, so a nose, a wingtip and a fin all see the same contact dynamics.

| Venue | Contact frequency | Damping ζ | Friction μ |
|---|---|---|---|
| Grass | 75 rad/s | 0.7 | 0.6 |
| Gym floor | 260 rad/s | 0.35 | 0.35 |

**Body–body collisions** use sphere pairs with a per-part bounding-sphere broad phase.

**Launchers:**

- Hand: initial velocity, path angle, nose attitude and bank.
- Catapult: a real rubber-band loop with neo-Hookean force `F = 2n·A·(E/3)(λ − 1/λ²)·η`, where η is the hysteresis efficiency. It pulls on the hook until the band goes slack, and warns if the stretch exceeds the snapping strain.
- High-start: bungee plus line. The ring drops off the open hook when the line pulls aft of the hook or goes slack.
- Drop: starts in trimmed gliding flight.

**Air and weather.** ISA pressure at the field elevation, with temperature setting density and Sutherland viscosity. Wind follows a log profile (z₀ = 3 cm); gusts are a first-order Gauss–Markov (Dryden-like) process per body; thermals are a Gaussian updraft column drifting with the wind. The hill venue is a 14° slope beyond the launch point.

## 9. Analysis (`analysis.c`)

All analysis runs through a **probe world**: the same code as flight, with every part in one rigid body, far from the ground, and the induced field iterated to convergence. What you see in the workshop is therefore the same physics that flies.

- **Trim**: scan α for a stable Cm = 0 crossing with CL > 0, refine by bisection, then iterate V from CL and the glide angle from CD/CL (Reynolds-number consistent).
- **Neutral point**: least-squares −dCm/dCL over α = 0–4°, the classical linear-range definition. The static margin is expressed in % of the mean aerodynamic chord.
- **Speed polar**: CL, CD and Cm against α, converted to sink and airspeed.
- **Dynamic modes**: central finite differences of the full 6-DOF equations, using a 9-state perturbation (body velocities, rates and a rotation vector). The longitudinal 4×4 and lateral 5×5 blocks go through balancing, Hessenberg reduction and double-shift QR. Each mode is classified by its eigenvector (speed versus angle of attack, sideslip versus bank), found by complex inverse iteration. Coupled roll–spiral oscillations, common on low-aspect-ratio deltas, are recognised.
- **Structure**: joint utilisation in the trimmed glide (so "breaks at N g" is 1/U) and at launch (peak band force at the hook, inertial relief elsewhere). Wing flex comes from cantilever double integration of the strip lift against EI(y).
- **Release**: tension in the trimmed glide; a 1 g level-flight speed sweep finds where the magnets let go and where the trigger trips; the trigger's Cl is measured in the trim state for the `F = ½ρV²ACl` readout; and the bench-calibration weight is preload ÷ arm.
- **Balance & trim assistant**: iterates nose ballast until the static margin reaches its target (8 % for tailless, 12 % with a tail). It then sets stab incidence, or elevon reflex on a tailless glider, by secant iteration so the trim α sits at 97 % of the best L/D on the fast side, rounded to ¼°.

## 10. Validation summary (from `make test` and the CLI)

| Check | Result |
|---|---|
| Free fall of a 100 g lead weight over 0.5 s | 1.226 m (theory 1.226 m) |
| Energy in still-air glide | never increases |
| Momentum across a magnet release | conserved within 0.05 m/s |
| Reruns with identical inputs | bit-identical |
| Thin-plate mass and roll inertia | within 1 % and 2 % |
| Profile-fuselage mass | within 1 % |
| Phugoid period, 4×4 linear model vs. time-domain simulation | 4.20 s vs. 4.24 s |
| Eigen-solver | matches numpy to 1e-5 |
| Lift slope, AR 6 plate | 4.2/rad (lifting-line theory about 4.4) |
| Broadside plate | Cd 1.2 |
| Thick section at Re 20,000 | more than 2× the drag at Re 200,000 |
| Sanded trailing edge | lower drag than square |
| Balsa chuck glider (kids' preset) | 6.4:1 glide, 0.58 m/s sink at 3.7 m/s (typical 5–8:1) |
| Balsa orbiter delta | 3.6:1 at 5.5 m/s (delta chuck gliders typically 3–5:1) |
| Paper dart | about 4.5:1 (typical 4–6:1) |

## 11. Not modelled

Flutter, aeroelastic twist, propeller effects, humidity (balsa absorbs water), tissue sag, unsteady stall hysteresis and downwash lag. Rubber bands are treated as massless. Warps can be approximated with panel twist.
