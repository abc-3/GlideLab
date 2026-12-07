# File formats

## `.glider` design files

A `.glider` file is plain UTF-8 text with one keyword per line, followed by its values. Strings are in double quotes. `#` starts a comment. Units are **millimetres, degrees and grams**. The design frame has its origin at the datum (usually the nose tip), x pointing aft, y to the right and z up.

```
glider "Kids' first glider"
author "GliderLab preset"
notes "Child-friendly: rectangular wing and tail slot into a pre-cut profile fuselage ..."
hook "Fuselage" 60.00 0.00 -22.00          # part carrying the launch hook, x y z

part body "Fuselage"
  group "Glider"                # parts with the same group form one glider
  pos 0.00 0.00 0.00            # nose of a body / root leading edge of a surface / centre of ballast
  measured_g 2.31               # optional: real weight of the finished part
  color F2F2EE 222222           # optional paint: main and secondary (hex RRGGBB, no '#')
  body profile                  # stick | profile | loft | tube
  size 300.00 3.18 28.00        # length, width (sheet thickness for profile), height
  shape 0.200 0.400 0.500       # nose length, tail taper (fractions of length), nose bluntness 0..1
  build solid                   # solid | hollow | printed
  material "balsa_medium"
  wall 1.00                     # mm, hollow / printed
  infill 10.0                   # %, printed
  outline 0.00 0.00 300.00 0.00 ...     # profile only: x z pairs (mm), any simple polygon
  stripe 0.420 0.050            # optional paint stripe (colour 2), bottom and height as fractions of body height
  decor_gsm 5.00                # optional paint / decal mass, g/m² of surface
end

part surface "Wing"
  group "Glider"
  pos 70.00 0.00 0.00
  role wing                     # wing | hstab | fin | canard | winglet | trigger
  mirror 1                      # 1 = symmetric left/right pair
  roll 0.00                     # 90 = vertical fin
  incidence 1.50                # leading edge up positive
  root_chord 70.00
  panel 160.00 70.00 0.00 7.00 0.00     # span, tip chord, LE sweep, dihedral, twist (repeat, max 4)
  airfoil flat_plate 4.00 0.00  # flat_plate | cambered_plate | flat_bottom | symmetric | undercamber | reflex ; t/c %, camber %
  structure sheet               # sheet | solid | built_up | printed | folded_paper
  material "balsa_light"
  sheet_t 1.588                 # mm (sheet / folded layer / rib stock)
  layers 1                      # folded paper layers
  cover "tissue"                # built_up only
  spar_mat "balsa_hard"         # built_up only
  rib_spacing 40.00             # built_up only
  spar 3.00 3.00                # built_up only: main spar width, depth (mm)
  wall 0.45                     # printed only
  infill 0.0                    # printed only
  edges rounded rounded         # leading, trailing: square | rounded | airfoiled
  flap 0.250 -3.00 0.00 0.000 1.000     # chord fraction, deflection (+TE down), aileron differential, span from, to
  center_joint continuous pva   # butt | brace | tape_wrap | continuous ; adhesive id
end

part ballast "Nose clay"
  group "Glider"
  pos 10.00 0.00 -18.00
  item clay 1 2.00              # item id, count (discrete items), grams (clay / lead)
end

joint "Wing slot"
  parts "Fuselage" "Wing"       # parent, child
  style slot                    # butt | saddle | slot | lap | magnet | fold
  adhesive pva
  at 87.50 0.00 0.00            # optional: disables automatic geometry
  normal 0.0000 0.0000 1.0000   #   parent -> child direction
  axis 1.0000 0.0000 0.0000     #   bond length direction
  bond 70.00 3.18               #   bond length, width (mm)
end

joint "Orbiter magnets"
  parts "747 cradle" "Orbiter fuselage"
  style magnet
  adhesive epoxy                # what holds the magnets in
  at 495.00 0.00 118.00
  normal 0.0000 0.0000 1.0000
  axis 1.0000 0.0000 0.0000
  bond 60.00 6.00
  magnet N42 4.763 1.588 2 60.00   # grade, diameter, thickness (mm), pairs, spacing
  cover 0.300 0.700             # wood / paint over the magnet faces on each side (mm)
  counterpart magnet 1.000      # magnet | steel ; steel thickness (mm)
  measured_pull_g 190           # optional: measured pull per pair (g-force)
  friction 0.300
  pegs 3.000                    # N of shear the cradle pegs can take
  release aero_trigger          # none | aero_trigger | timer | manual | timer_trigger
  trigger "Release trigger" 30.00 3.00 0.45 1   # trigger part, arm (mm), lever arm (mm), spring preload (N·mm), latch+kicker (1/0)
  timer 2.00 6.00               # timer (s after launch / tow release), kicker or servo force (N)
end
```

Names must be unique. Joints refer to parts by name. A surface must have at least one `panel`. Parts that no joint connects become separate bodies and fall off; the workshop warns about this.

## `data/materials.txt`

`data/materials.txt` is optional. It lets you add materials or override built-in ones without recompiling; the built-in table lives in `src/engine/materials.c`. Units in this file are friendlier than SI:

```
material balsa_contest          # new id (or an existing id to override it)
  name = "Balsa, contest (4.5 lb/ft3)"
  class = wood                  # wood paper foam plastic composite film metal clay magnet
  density = 72                  # kg/m³
  E = 1.5                       # GPa along the grain
  E_cross = 0.05                # GPa across the grain
  mor = 8                       # MPa bending strength along the grain
  mor_cross = 0.35              # MPa across the grain
  shear = 0.8                   # MPa
  tension_cross = 0.3           # MPa
  roughness = 30                # µm equivalent sand-grain roughness as finished
  glue_factor = 1.0             # bond efficiency (cedar 0.7)
  stock_mm = 0.79 1.59 2.38 3.18
  notes = "Hand-picked featherweight sheet"
end
```

## Flight log (`flightlog.txt`)

The flight log has one flight per line, as tab-separated `key=value` pairs: date, design, launch, venue, wind, challenge, score, verdict, released, breaks, collisions, max_alt, max_speed, and `bodyN=name|seconds|metres`. It is easy to grep or import into a spreadsheet.

## Telemetry CSV

*Export CSV* in Flight test writes the recorded flight at 60 Hz in this format:

```
t,body,name,x,y,z,speed
```

`gliderlab-cli fly … --csv file` writes the CLI flight at 100 Hz in this format:

```
t,body,x,y,z,speed,airspeed,alpha_deg,load_n
```
