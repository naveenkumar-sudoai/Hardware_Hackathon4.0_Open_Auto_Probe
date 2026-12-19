5-BAR FLYING PROBE TESTER - FINAL BUDGET BUILD (two arms)
=========================================================
What this version is
  - Arms: 3 mm acrylic, two glued plates per link, turning on plain M3 x 25 screws. No ball bearings.
  - Base: 3 mm MDF deck, towers, one fixture plate and a corner fence. Everything in MDF is GLUED (epoxy), not screwed.
  - Demo build: there are NO board clamps. The board rests on the fence ledges in the rear-left corner; a small piece of
    tape or putty on its front-right corner keeps it from sliding.
  - No rails, no enclosure. The deck stands on six laser-cut foot pads.
  - Power: 24 V 2 A adapter into two Mini MP1584 buck modules set to 5.0 V (one per arm), a 220 uF capacitor on each.
  - Probe: home-made spring pin (a 30 mm sewing pin or needle + the shop's 5 x 10 mm spring) in a printed holder.
    The pin is TILTED 15 degrees so its tip lands about 14.6 mm ahead of the head. This lets the two probes reach pads
    about 6 mm apart front-to-back (about 13 mm side by side); with vertical pins the limit was about 25 mm.
    FIRMWARE: the tip is not on the joint axis. Add a tool offset of 9 mm beyond the probe joint along the left distal
    link and 11.5 mm to the side away from the right distal link.

Laser files (millimetres, nominal size, layer CUT; apply kerf compensation in the laser software)
  dxf/<part>__<material>__x<qty>.dxf     one part per file
  sheet_layout__3mm_MDF.dxf              MDF parts nested on 600 x 400 mm sheets
  sheet_layout__3mm_acrylic.dxf          acrylic arm parts (fits a piece of about 300 x 300 mm)
  cut_list.csv                           part, material, quantity, area and cut length for pricing
  Totals: 52 pieces, about 1,870 cm2 of parts, 16 m of cutting (32 MDF pieces, 20 acrylic).
  MEASURE both sheets first. If either is not 3.0 mm, change T3 in flying_probe_5bar_final.py and re-run.

3D printed, per arm (print two sets, 15-20 % infill): head_carriage, z_slider, z_pinion_12T_m1, probe_holder

Fasteners to buy (Rs 471 from the shop list)
  M3 x 25 screw x6 (pivots), M3 nut x6, M3 washer x18, M3 x 6 pan head x8,
  cable ties x10, G-Seal epoxy x1, jumper wire packs x2. Two 5 x 10 mm springs for the probes (Rs 20).
  The servos' own packet screws hold the servos to the towers and the links to the plastic horns.

Assembly order
  1. Dry-fit one tower (2 side walls, 2 end walls, top plate) and drop a servo in before any glue. Then epoxy all four towers
     into their deck slots. Glue the six foot pads under the deck.
  2. Glue fixture_plate to the deck, centred 150 mm in front of the rear servo axes, then fence_ledge and fence_wall
     in its rear-left corner.
  3. Links: glue plates in pairs (8 proximal -> 4 links, 4 + 4 distal -> 4 links). Glue two spacer_discs on top of each
     LEFT proximal link at the elbow hole.
  4. Proximal links onto the plastic servo horns. The four small holes are a placeholder pattern: mark through your horn and
     drill to suit, then use the packet screws.
  5. Pivots (M3 x 25 from below, nut on top, washers as below). Tighten until the joint just binds, back off a little,
     then lock the nut to the screw with a small dab of epoxy on the thread ABOVE the nut only.
       Left elbow : screw head | proximal | 2 spacer discs | 2 washers | left distal | washer | nut
       Right elbow: screw head | washer | proximal | washer | right distal | washer | nut
       Probe joint: screw head in the carriage counterbore | carriage ear | washer | right distal | washer | left distal | washer | nut
  6. Probe head: the two pegs on the carriage plug into the two holes of the left distal link; epoxy them.
     Stepper with two M3 x 6 into the motor plate; pinion on the shaft; slider in the channel.
  7. Probe: push the pin down the slanted bore of the holder, thread the spring onto it through the side opening, then put
     a bead of epoxy on the pin just below the spring. The spring pushes the bead (and the pin) down; the pin head stops it
     falling out. Solder the test lead to the pin head. The holder's nose points away from the stepper motor.
  8. Boards: cable-tie each one through its pair of deck slots. GLYPH C3 sits inside glyph_cradle_frame (glued to the deck).
     DC jack in jack_bracket (glued). SET BOTH MP1584 MODULES TO 5.0 V BEFORE CONNECTING ANYTHING.

Known limits (nothing here has been built or tested)
  - Plain M3 pivots on threaded screws have play and will wear the acrylic holes; expect about 1 mm class accuracy at best.
  - Glued joints cannot be taken apart: dry-fit first.
  - Closest two-probe spacing in simulation: about 6 mm front-to-back, about 13 mm side by side (top-down outline check).
  - The tilted tip slides about 0.25 mm sideways per 1 mm of spring compression; keep Z over-travel small.
  - 12 control lines are needed for two arms; check them against the GLYPH C3's free pins.
