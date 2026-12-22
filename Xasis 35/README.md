# Xasis 35: new chassis and suspension points (baseline from 2026-12-08)

The inputs for the rework onto the new chassis. They replace `Xasis 33.3`
(`MONT_CHASSI_SUSP_MOTOR/`) and the pick-ups that the concepts in
`Ultimos conceitos/` and `projects/rocker_concepts/` were built on. Those stay
as they are, for reference.

| File | What it is | Source |
|---|---|---|
| `Xasis 35.SLDPRT` | New chassis part (received 2026-12-08) | `cad` |
| `relatorio_pontos_suspensao.pdf` | Suspension points report: four wishbones (outer point + two inboard pivots each) and the two wheel centres, left side; the right side is mirrored | as given by its author |
| `pdf_report_suspension_points.SLDPRT` | The report's points sketched in SolidWorks, in the PDF's frame (made 2026-12-07, moved here from `projects/cad/`) | derived from the PDF |
| `pdf_points.json` | The report's numbers (§4, §5), typed in once, left side, PDF frame | the PDF |
| `SUSP_PDF.SLDPRT` | The report's suspension in the chassis frame: the points sketch `PDF_pontos` and one round bar per wishbone leg | built from `pdf_points.json` |
| `RODA_ESTRELA.SLDPRT` | The team's wheel ("roda estrela"), copied from `Ultimos conceitos/SUSP_W/`, with its `P_CENTER` / `P_CENTER_B` reference points | team CAD |
| `SUSP_DIA/` | The team's front dampers (with springs), rockers, rocker tabs and damper support, from `Mont_SuspDia.zip` (2026-12-08), and `placement.json` with their poses on the chassis | team CAD |
| `MANGAS/MANGA_<FL,FR,RL,RR>.SLDPRT` | First sketch of each upright, from the PDF points | built |
| `MANGAS/UPRIGHT_<FL,FR,RL,RR>.SLDPRT` | The fabricated uprights (weldments, one body per piece), `MONT_UPRIGHTS.SLDASM` with the four on the car, joined STEP / STL, and `UPRIGHTS.md` with the check, `UPRIGHT_SIMULATIONS.pptx` with the simulation pictures | `_gerador/upright_weldment.py`, `build_upright.py`, `check_upright.py`, `simulate_upright.py`, `render_upright.py`, `build_upright_deck.js` |
| `DIRECAO/Cremalheira.SLDPRT` | The team's rack bar (from Downloads, 2026-10-17) | team CAD |
| `DIRECAO/steering.json`, `DIRECAO/BARRAS.SLDPRT` | The chosen rack station, tie-rod points, and the tie rods and rear toe links | `_gerador/rack_study.py` |
| `DIRECAO/toe_link.json` | The rear toe-link points and their checks | `_gerador/toe_link_study.py` |
| `BALANCIM/` | The new front rocker plates (`BALANCIM_X35_FL/FR`), the pullrods (`PULLRODS`), the team's coil-over split to show it at ride (`AMORTECEDOR_CORPO/HASTE`), and `rocker.json` | `_gerador/rocker_plate_study.py` |
| `LOADS/upright_loads.md`, `.json` | Forces at the upright's connections, front and rear, per load case (input for the topology optimisation) | `_gerador/upright_loads_study.py` |
| `BRAKES/` | The team's brake disc and calipers (`FREIO 2027`, from Downloads 2026-12-18), and `brakes.json` with their placement | team CAD; `_gerador/brake_study.py` |
| `LOADS/brake_loads.md`, `.json` | Caliper bolt forces and bearing loads per case | `_gerador/brake_study.py` |
| `TO/` | Design space for the uprights' topology optimisation: `ESPACO_PROJETO_<FL,RL>` (where material may go), `NAO_PROJETO_<FL,RL>` (fixed clevis ears), STEP / Parasolid `.x_t` / STL copies, and `MONT_TO.SLDASM` to check them with the wheels; the TO result: `RESULT_<FL,RL>.stl` / `.png`, `TO_RESULT.md`, `to_result.json` | `_gerador/design_space_study.py`, `build_design_space.py`, `to_run.py` |
| `MONT_XASIS35_SUSP_PDF.SLDASM` | Xasis 35 with `SUSP_PDF`, four wheels, the team's rocker tabs and damper support, the new rockers, pullrods and coil-overs at ride, the four uprights, the rack and the tie rods, all fixed | built |
| `_gerador/build_pdf_suspension.py` | Builds the last two through SolidWorks | |

The VD Studio project with these points stays with the other projects (VD Studio
looks for projects there): `projects/FSAE_2027_pdf_report_points.vdproj.json`.

## Geometry from CAD (2026-12-20): the master for everything below

Designer's rule: **the CAD is the master**. `_gerador/x35geo.py` builds the
geometry every study and builder now reads (`cad_points.json`, chassis frame,
and the VD Studio project `projects/FSAE_2027_xasis35_cad.vdproj.json`):

| What | Source | Change from the PDF-as-is baseline |
|---|---|---|
| Inboard wishbone pivots | the chassis pickup nodes (sketches `PSD` / `PST`), the node nearest each PDF pivot | ~18-19 mm outboard (16.8-19.0 mm), see the table below |
| Ball joints, wheel centres | the PDF's points **as the team placed them** in `Mont_SuspDia.SLDASM` (`sketch susp`): (x, y, z)_ch = (-x, y + 9.1935, -z + 1.1976)_PDF | 9.19 mm rearward, 1.20 mm lower |
| Tyre | loaded radius **252.6 mm** (the tyre CAD's radius), so the ground is at chassis z = +82.80 | was 246 (ground at z = 75) |
| Static camber | **-1.5° built into the upright**: the spindle, bearing bore, hub, disc and caliper tilt with the wheel | was 0° in the CAD |
| ISO frame | x = -y_ch - 111.81 (front wheel centres at x = 0), z = 82.80 - z_ch | was x = -Y_pdf - 120.4, z = Z_pdf + 75 |

What moved downstream (re-solved in this order: `x35geo` → `rack_study --write`
→ `toe_link_study` → `rocker_plate_study --write 50 75 5` →
`upright_loads_study` → `brake_study --write` → `design_space_study` →
`build_pdf_suspension --force` → `build_design_space` → `to_setup`):

- Static KPIs (front / rear): KPI 10.16°, caster 5.01° (unchanged); scrub
  19.1 → 18.1 mm, trail 21.4 → 22.0 mm; RC 31.8 → 33.5 mm front, 47.9 → 53.3 mm
  rear; tracks at the patches 1253.2 / 1205.2 mm.
- Steering (station "ahead", 2027 arm angle): rack 155.6 mm above the ground
  (chassis z -88.8, 1.1 mm lower than before in the chassis), 57.1 mm ahead of
  the axle, tie rod 473.4 mm, **Ackermann 26.5 %** (was 29 %), bump steer
  0.18° peak.
- Rear toe link: inboard on the chassis LCA rear node, z for zero bump steer;
  link 360.5 mm, linear bump steer 0.0007°/mm.
- Front rocker (same layout, 50 / 75 / +5°): MR 0.535 / 0.506 / 0.459
  (−15.0 %, was −13.8 %), damper end moved 17.4 mm, margins 10.1 / 10.7 mm.
- Joint load peaks changed by < 3 % except the front tie rod (514 → 605 N).
  Front pad force 5.1 kN, 4.4 kN per caliper bolt at 1.5 g braking.

Parts (designer: "you choose", 2026-12-20; details in `TO/TO_SETUP.md` §5):

- **Rod ends:** SKF SIKAC 8 M (female M8; C 7.2 kN, C0 9.15 kN) at every joint
  but the front UBJ. Peak radial 3.07 kN (rear LBJ), 4.6 kN × 1.5.
- **Front UBJ: a stud ball joint** (12 mm tapered stud class, housing on the
  UCA, stud down into a boss on the upright), on the axis of least
  misalignment (6.5°). Its load is mostly vertical, so it pushes ~2.1 kN along
  any bolt axis that keeps the misalignment in range (9-11° budgets: 2.08-2.01
  kN): a rod end cannot take that. A 1/2" spherical bearing (Timken Aurora
  COM-8T-63, 12°, 58.9 kN radial) in a double-shear clevis was tried and
  rejected: the joint sits 22.4 mm inside the rim along its bolt, and at every
  axis within the bearing's misalignment the top ear hits the rim (best
  -3.3 mm). The stud joint clears the rim by 3.1 mm. Its sizes are estimates
  until the part is bought. The axis search now also keeps every clevis ear
  2 mm inside the rim (`EAR_RIM_CLEAR_MM`).
- **Wheel bearing:** SKF 3208 A-2RS1 (C 48 kN, C0 36.5 kN). **Hub nut:** SKF
  KM 8 + MB 8. **Rear CV bell:** Ø 90 (estimate). **Material:** welded AISI
  1020 (Sy 210 MPa, the TO's stress limit). **TO solver:** Altair OptiStruct.

Checks after the switch: `MONT_TO` interferes only where intended
(design × non-design) and with the placeholder wishbone bars at the joints;
the caliper touches the rear non-design region by 0.1 mm³. In
`MONT_XASIS35_SUSP_PDF`, the wishbone bars now enter the frame tubes at the
nodes (the pivots are on the node centrelines: brackets not drawn), and the
**rear toe link's inboard point lies on a PST tube** (0.5 mm from its
centreline), since its rule puts it above the LCA rear pivot, now a node: its
bracket must hold the rod end off the tube, so re-run `toe_link_study.py` with
the bracket's point. The front tie rod passes 30.5 mm from the nearest tube.

The sections below describe the method as first built on the PDF's own
points; their numbers are from before this switch unless they say otherwise.
`LOADS/`, `TO/` and the JSON files are current.

## Frames: PDF, chassis CAD, ISO 8855

| PDF | Meaning | Xasis 35 CAD | ISO 8855 (this repo) |
|---|---|---|---|
| X | lateral, + to the car's **left** | -x (CAD X+ is right) | y |
| Y | longitudinal, + to the **rear** | y | -x |
| Z | up | -z (CAD Z+ is **down**) | z |

The PDF and the chassis CAD share their origin: on the centreline, at the front
LCA's rear pivot station, 42.4 mm below the lower pick-up nodes. So the PDF's
"Z = 0 is the ground" is really the **chassis datum, not the ground**: that is
why its wheel centres sit at Z = 171 mm. Where the ground is (ride height) is
not in the report.

`FSAE_2027_pdf_report_points.vdproj.json` applies x = -Y_pdf - 120.4 and
z = Z_pdf + 75, which puts the front wheel centre at x = 0.6, z = 246. Check
those two offsets against the real ride height before relying on that project.

## The assembly (`MONT_XASIS35_SUSP_PDF.SLDASM`)

Built with `python -I _geradoruild_pdf_suspension.py` (add `--force` to
rebuild; it refuses to overwrite otherwise). `SUSP_PDF.SLDPRT` is drawn
directly in the chassis frame, with (x, y, z)_CAD = (-x, y, -z)_PDF and no
shift, so both components are simply fixed at the assembly origin. Read back
from the saved part, all 28 points (8 wishbones, 4 wheel centres) are the
PDF's to 0.001 mm.

- The bars are Ø 16 mm round bar, a **display placeholder**: the PDF gives no
  tube sizes. Each bar is a circular sweep along its own 3D sketch line
  (`<arm>_perna_<n>_eixo`), so the diameter is an editable dimension.
- UCA in blue, LCA in orange. Wheel centres are points in `PDF_pontos`. No
  uprights, tie rods or dampers: the report has none.
- Four `RODA_ESTRELA` wheels, fixed, with `P_CENTER` (the wheel centre, on the
  part's mid plane, 77.39 mm inboard of the hub face) on the PDF's wheel
  centres, the hub face outboard and the spin axis straight across the car:
  **0 camber and 0 toe**, because the report gives neither. Checked in the
  build: each `P_CENTER` is on its PDF centre to 0.000001 mm.
- The tyre is 505 mm in diameter. With the wheel centre 171 mm above the
  chassis datum, the undeflected tyre reaches 81.6 mm *below* that datum. The
  ground would then be there, and the lower pick-up nodes about 124 mm above
  it. That is this tyre's free radius, not a ride height anyone has chosen.
- Interference (SolidWorks, static): no wheel touches anything. The bars
  overlap the frame tubes at 80 places, near the pivots: the PDF's pivots are
  3-18 mm from the tube centrelines and no brackets are drawn.
- Opening the assembly rebuilds `Xasis 35.SLDPRT` and marks it modified. The
  model does not change (same bodies, sketches and features), but answer
  **No** for it when SolidWorks asks to save, so the file stays as received.

### The PDF's pivots are not on the chassis nodes

Every inboard pivot sits off the nearest pick-up node of the chassis sketches
`PSD` / `PST` by almost the same amount: **18 mm inboard**, 3 mm forward and
0.6 mm lower (front UCA: 13-23 mm). The same pattern on all 16 pivots points to
a systematic difference between the report and this chassis (an older or
narrower frame, or pivots deliberately moved), not to typos. The assembly
places them where the PDF says. Ask the report's author which one is meant
before designing brackets.

| Pivot (left; the right mirrors) | PDF, chassis frame | Nearest node | Distance |
|---|---|---|---|
| FL UCA 1 | (-263, -218, -256) | PSD (-280.0, -202.1, -257.9) | 23.4 mm |
| FL UCA 2 | (-263, -17, -247) | Tri_Meio (-275.8, -13.4, -249.1) | 13.5 mm |
| FL LCA 1 | (-212, -3, -43) | PSD (-230.0, 0.0, -42.4) | 18.3 mm |
| FL LCA 2 | (-212, -238, -43) | (-230.0, -232.4, -51.2) | 20.5 mm |
| RL UCA 1 | (-218, 1342, -255) | PST (-234.6, 1348.8, -254.1) | 18.0 mm |
| RL UCA 2 | (-262, 1220, -263) | PST (-280.0, 1223.0, -262.4) | 18.3 mm |
| RL LCA 1 | (-183, 1322, -54) | PST (-201.0, 1325.0, -53.4) | 18.3 mm |
| RL LCA 2 | (-221, 1156, -54) | PST (-239.0, 1159.0, -53.4) | 18.3 mm |

Node positions are from `projects/cad/Xasis 35_survey.json`.

## What the report does not give

As the PDF says itself (§8): no upright / ball-joint details beyond the wishbone
tips, no tie rods or toe links, no wheel offset, no pushrod or damper points.
Those are still design values (`design_intent`) or come from the chassis CAD.

## Front dampers and rockers (`SUSP_DIA/`)

Taken from the team's front assembly `Mont_SuspDia.SLDASM` (in
`Mont_SuspDia.zip`): `Amortecedores_Dia.SLDASM` (the two coil-overs,
`Amortecedor.SLDPRT` with its spring, and the damper support
`Suporte amortecedor.SLDASM`), four `balancim` rocker plates and four
`aba_balkancim` rocker tabs. The zip's own chassis, wheel and sketch were not
taken: ours are already here.

- **Placement.** The zip's `Xasis 35.SLDPRT` has the same frame as ours
  (identical box and PSD / PST pick-up sketches; it has 5 more bodies and a
  different `Tri_Meio` sketch). So each part's pose relative to *their*
  chassis is its pose on ours. `SUSP_DIA/placement.json` records those poses.
  The build inserts every part fixed at its pose and checks the 7 parts inside
  `Amortecedores_Dia` against their recorded poses (all exact).
- **Their PDF alignment differs from ours by 9.19 mm.** The zip's
  `sketch susp.SLDPRT` holds exactly the PDF's points (sketches
  `Braços Susp`, `Centro das Rodas`). Its author placed it with the same turn,
  (-x, y, -z), but moved it **9.19 mm rearward and 1.2 mm down** (chassis
  +y, +z) against the chassis; their wheels follow it. This repo's `SUSP_PDF`
  and wheels use no shift. The dampers and rockers are placed relative to the
  chassis, so they sit where the team drew them, but our wishbones and wheels
  are 9.19 / 1.2 mm away from where theirs were. There is no pushrod in either
  assembly yet. Settle which alignment is meant (same question as the 18 mm
  pivots above).
- **Interference.** The new parts touch nothing of ours. Each coil-over
  overlaps its own support by about 0.5 mm³ (4 places, 2 mm³ in all), as in
  the team's assembly.

## Uprights: first sketch (`MANGAS/`)

One part per corner, drawn in the chassis frame from the PDF's points and
fixed at the assembly origin. Each has:

- a 3D sketch `eixos`: the kingpin axis (lower to upper wishbone tip), the
  spindle axis from the kingpin (at wheel-centre height) through the wheel
  centre to the hub face, and the wheel-centre point;
- a bearing housing on the spindle (Ø 80 x 40 mm, outboard face 10 mm inboard
  of the wheel-centre plane), a ball-joint boss on each tip (Ø 36 x 24 mm,
  along the kingpin) and a Ø 24 mm round arm from the housing to each boss.

**Every size is a placeholder** (`UPRIGHT` in `_gerador/build_pdf_suspension.py`):
nothing here is a bearing, ball-joint or hub selection. Each solid is a
circular sweep along its own sketch line, so diameters and end points can be
edited. The PDF has no tie-rod or toe-link point; the front steering arm and
the rear toe-link arm are now drawn from the earlier stages' rules (see the
steering and rear toe link sections below). Not drawn yet: the hub, the brake
disc and the caliper.

What the PDF points give (left side, 0 camber, 0 toe, ground at the tyre's
free radius of 252.6 mm below the wheel centre):

| | Front | Rear |
|---|---|---|
| KPI | 10.2° | 9.1° |
| Caster | 5.0° | 0.0° |
| Kingpin length (ball joint to ball joint) | 255.9 mm | 253.2 mm |
| Spindle length (kingpin to wheel centre, at wheel-centre height) | 56.8 mm | 53.6 mm |
| Scrub radius at the ground | 11.5 mm | 13.1 mm |
| Mechanical trail | 22.0 mm | -1.0 mm |
| Ball joints from the wheel axis | 135.5 / 116.4 mm | 134.0 / 116.0 mm |

Interference: the uprights touch nothing but the wishbone bars, where those
end at the ball-joint centres. No upright touches a wheel. That is static, at
0 steer, without the hub, the disc or the caliper.

## Steering: rack station and tie rods (`DIRECAO/`)

There was no rack position for Xasis 35, so it follows the method of the
earlier stages (`steering_geometry.py`, the 2027 team project), changing only
what the new parts force. `_gerador/rack_study.py` does the work on VD
Studio's engine (DWSolver), using `projects/FSAE_2027_pdf_report_points.vdproj.json`.

- **Steering arm: the 2027 rule, unchanged.** The tie-rod outer point is
  40 mm up the kingpin from the lower ball joint, then 80 mm forward at -12°
  (`_tro_from_arm_params`; it reproduces the 2027 project's point to
  0.000000 mm).
- **Inner points come from the rack CAD.** `Cremalheira.SLDPRT` is a Ø 17 x
  265 mm bar whose eye holes are at ±120.5 mm. That fixes the half length,
  which 2027 had solved freely (±270 mm). Its 80 mm of teeth match the
  2027 travel of ±38 mm.
- **Zero bump steer comes from the rack height.** With the half length fixed,
  2027's zero-bump-steer condition is solved for the height instead.
- **The station moved.** 2027's station (30 mm behind the axle) is inside
  the team's new damper set, so the rack goes to the first clear station
  ahead of or behind that set (25 mm from its box).

| Station | Ahead (chosen) | Behind |
|---|---|---|
| Rack, from the front axle | 48.5 mm ahead | 68.4 mm behind |
| Rack height (zero bump steer) | 149.0 mm above ground | 148.0 mm |
| Tie rod (band 150-350) | **474 mm** | **497 mm** |
| Ackermann at 10° (band 60-120 %) | **28.9 %** | 64.9 % |
| Steering-wheel torque, max (≤ 10) | 9.4 N·m | **12.1 N·m** |
| Rod-end misalignment, max (≤ 12°) | 7.9° | 7.9° |
| Steering ratio, on centre | 4.87:1 | 4.61:1 |
| Bump steer, linear / peak | 0.00002 °/mm / 0.15° | 0.00002 °/mm / 0.16° |

Ground is 75 mm below the PDF's Z = 0, as in the PDF-points project.
**Behind is not buildable**: its tie rods pass through the team's rockers
(at the rockers' lateral position they are at x -30 to -3 mm and z 156-161 mm,
inside the rocker boxes). Ahead clears them by 35 mm or more. So the assembly
uses **ahead, with the 2027 arm angle**. In the chassis frame, the rack centre
is at (0, -169.5, -74.0) mm. Its consequences are flagged, not fixed:

- The tie rods are 474 mm long, beyond the 2027 band of 150-350 mm. That
  is what eyes at ±120.5 mm give.
- Ackermann is 28.9 %, below the 2027 band of 60-120 %. No arm angle reaches
  2027's 100 % target here. At -30° it is 70 % (in band), so the arm angle is
  the lever, at the cost of the other numbers. That needs re-checking.
- The checks are static: the interference is at zero steer and ride height.
  No sweep over steer and travel was run in the CAD.

### The tie rod, rack to upright (`steering.json` → `tie_rod`)

Defined from the earlier stages' rules where they have one, and from the rack
CAD where it forces the choice. Sizes are estimates until parts are picked.

| | Definition | From |
|---|---|---|
| Centre-to-centre at ride | 474.0 mm (rack eye to the upright joint) | rack study (ahead station) |
| Rod ends | spherical, male thread, **10 mm bore**, ball 14 mm wide, housing Ø 28 mm | bore = the rack's Ø 10 mm eye; ball width = earlier rod-end size |
| Bolt axes | **vertical at both ends** | `RodEndBolts` default (earlier stages) |
| Inner joint | rod end **under** the rack's 6 mm eye tab, single shear, M10 bolt, 6 mm spacer | the rack is a single tab |
| Outer joint | **double-shear clevis** on the upright's steering arm, vertical M10 bolt, 3 mm misalignment spacer each side | earlier stages' clevis |
| Tube | Ø 16 mm, threaded inserts, one end left-hand; about 406 mm long (34 mm from each joint centre to the tube) | earlier stages' rod size |
| Rod-end misalignment | 7.9° inner / 7.6° outer over bump × steer (limit 12°) | rack study, vertical bolts |

Consequences of the rack's single tab:

- **The rod end sits beside the tab, not in it.** The ball centre is 16 mm from
  the tab's mid-plane (3 mm half tab + 6 mm spacer + 7 mm half ball). The spacer
  is 6 mm so that the Ø 28 mm housing clears the Ø 17 mm bar next to the 24 mm
  tab, and the 7.9° tilt.
- **The ball centre is what has to sit on the zero-bump-steer point.** So the
  rack itself sits 16 mm **above** it. The rack centre in the chassis frame is
  at (0, -169.5, -90.0) mm.
- **Why under, not on top.** With the rod end on top, the rack would sit
  16 mm lower and hit the two front floor tubes ("assoalho frontal",
  ±118.6 mm). Tried in SolidWorks: on top touches, under is clear.
- **The rack is turned to suit.** Its part X (the eye-hole axis) is vertical:
  rows `[0,0,1, 0,-1,0, 1,0,0]`.
- **Single shear on a 6 mm tab** is weaker than the earlier stages' double
  shear. It is flagged here, not sized: this tool does no stress work.

Toe adjustment by turning the tube (left/right-hand ends) is approximately
0.74° of toe per side per mm of tie-rod length. That comes from the on-centre
rack travel per wheel degree, 1.35 mm/°, and the rod is 6° off lateral. With
an M10 × 1.25 thread, one turn is 2.5 mm, about 1.9° of toe, so a quarter turn
is about 0.5°.

Built parts: on each front upright, a Ø 20 mm steering arm from the kingpin
(40 mm up) to a clevis at the outer point (yoke Ø 10 mm, ears 6 mm, 3 mm gap
each side of the rod end). `BARRAS.SLDPRT` holds, for each link, the two rod
ends (Ø 28 × 14 mm along the bolt), the Ø 10 mm shanks and the Ø 16 mm tube.
No rack housing or pinion is drawn, and the pinion side of the bar is not set.

Interference: the rack and the front tie rods touch nothing, and the clevis
gaps hold. The front tie rod passes 31.6 mm (centrelines) from the nearest
frame tube.

## Rear toe link (`DIRECAO/toe_link.json`)

The rear has no rack. The PDF gives no toe-link point either, so the link
follows the 2027 method: `scripts/geometry_summary.py` (`REAR_TOE_LINK_*`) and
`docs/GEOMETRY_AUDIT_2026-09-01_rev5.md` section 4 / `..._rev6.md` section 2.
`_gerador/toe_link_study.py` does the work, on the same engine and project as
the rack study.

- **Inboard (chassis): on the lower wishbone's rear bracket.** It has the
  same X and Y as `LCA_IN_REAR`, so one bracket carries both. Its height is
  the bump-steer knob: the zero of the linear rate is at 170.66 mm above the
  ground, and, as in 2027 (null 169.065, built at 169), the round number
  inside the 0.5 mm build tolerance is used: **171 mm**, 42 mm above the LCA
  pickup.
- **Outboard (upright): the 2027 rear steering-arm point, carried rigidly**
  from the 2027 rear upright onto the PDF's. It is expressed in the upright's
  own frame (lower ball joint, kingpin, wheel centre) and rebuilt there. It
  sits 56.2 mm behind the axle line (2027: 54.6 mm), which keeps 2027's sign
  of toe change under longitudinal load.

| | Xasis 35 (PDF) | 2027 design |
|---|---|---|
| Inboard, ISO (left) | (-1442.4, 183.0, 171.0) | (-1440.0, 175.0, 169.0) |
| Outboard, ISO (left) | (-1596.5, 523.7, 183.3) | (-1594.6, 520.8, 183.5) |
| Link length | 374.1 mm | 379.1 mm |
| Bump steer, linear (≤ 0.005 °/mm) | +0.0008 °/mm | -0.00015 °/mm (rev 6 audit) |
| Bump steer, peak over ±25 mm (≤ 0.3°) | 0.042° | 0.0125° (rev 6 audit) |
| Rod-end misalignment, inner / outer (≤ 12°) | 5.5° / 4.7° | - |
| Plan-view sweep | 24.3° | 21.3° (rev 5) |
| Gap to the LCA rear leg (centrelines) | 42.0 mm | 39.5 mm (rev 5) |

The 0.0008 °/mm comes from rounding 170.66 up to 171. The exact null gives
zero. The team project `FSAE_2027.vdproj.json` as it stands now reads
+0.002 °/mm on this engine: its rear geometry moved after the rev 6 audit,
and its toe link was not re-solved. So the 2027 column quotes the audit.

Built parts: a Ø 20 mm toe-link arm on each rear upright, from the kingpin
(level with the outboard point) to a clevis at the outboard point, and the two
links in `BARRAS.SLDPRT`. Both use the same rod ends, clevis and tube as the
front tie rod. The inner rod end's chassis clevis is not drawn, because its
bracket waits on the 18 mm question. These are placeholders.
Interference: each link crosses the frame tube at the rear lower-box corner
(PST sketch), 26 mm from its inboard end. This has the same cause as the
wishbone bars: the PDF's LCA rear pickup is 18 mm inboard of the chassis
node, so anything leaving that bracket passes through the tube. It goes away
when the 18 mm question is settled and the pickups sit on brackets. The links
touch nothing else.

## Front pullrod and the new rocker plate (`BALANCIM/`)

**The team's rocker could not be used as drawn.** Its plate (`SUSP_DIA/balancim`)
pivots on the chassis tabs (hole B, axis fore-aft). Its damper arm is 42.6 mm and its
rod arm 65.3 mm, 64° apart. It swings in the plane of the upper ball joint (y = -110,
the UCA tip is at -109, 0.8 mm away; this supports placing the PDF suspension
without the team's 9.19 mm shift). On the PDF suspension:

- a **pullrod from the UCA** to its rod eye passes almost through the pivot (a
  toggle: MR +2.6 / -2.3 / solver failures near the drawn pose), and turns the
  damper the wrong way once the damper is at mid-stroke;
- a **pushrod from the LCA** works the right way but is nearly horizontal:
  MR 0.12-0.19, against the earlier stages' 0.506.

**The team's coil-over is modelled fully extended** (`Amortecedor.SLDPRT`, eyes
220 mm apart = its extended length), which is why their assembly showed it at
218.5 mm with 1.5 mm of droop left.

**What was kept, what is new.** Kept: the team's pivot tabs, their coil-over and
its line, their plate style (two 4.76 mm plates, mid-planes at y -94.70 / -124.94,
holes Ø 6 pivot / Ø 6 rod / Ø 8 damper). New, by the earlier stages' method
(`rocker_concepts.make_spec`, in `_gerador/rocker_plate_study.py`):

- **Pullrod on the UCA** (`mount_body = "uca"`, like every pullrod in the rocker
  concepts). Its rod end is 25 mm below the UCA, in the rocker plane. The plane
  meets the UCA only between its legs, so the mount is 50 mm inboard of the upper
  ball joint, on a bracket across the legs (not drawn).
- **Damper at mid-stroke at ride** (191.5 mm, about 10 mm of stroke left at each
  end over ±36 mm of wheel travel), the earlier stages' rule.
- **The damper arm solved for MR 0.506 at ride** for a 75 mm rod arm.

**The trade-off, and the choice.** With both arms perpendicular, every layout's MR
falls 6-12 % in bump. Turning the damper arm makes it rise (-10°: +1.6 %), but
moves the damper eye up into the front-triangle diagonal (`Tri_Frente`): -6 mm in
SolidWorks. At this pivot, no layout both rises and clears the frame by the
earlier stages' 5 mm:

| Damper arm turned (rod arm 75 mm) | MR droop / ride / bump | Frame gap (≥ 5 mm) |
|---|---|---|
| -10° | 0.495 / 0.506 / 0.503 (+1.6 %) | -6.2 mm |
| 0° (perpendicular) | 0.518 / 0.506 / 0.476 (-8.4 %) | +2.4 mm |
| **+5° (chosen by the designer)** | **0.531 / 0.506 / 0.461 (-13.8 %)** | **+7.1 mm** |

Gaps are approximate (round 25.4 mm tubes, sampled points); SolidWorks
confirms the chosen layout clear. The chosen plate (left; the right mirrors x):

| | Chassis frame (mm) | |
|---|---|---|
| Pivot (team tabs) | (-253.4, -109.8, -60.6) | |
| Rod eye | (-314.7, -109.3, -17.4) | rod arm 75.0 mm |
| Damper eye | (-234.6, -110.4, -120.4) | damper arm 62.7 mm, 142.7° from the rod arm |
| Pullrod mount (UCA) | (-493.9, -110.9, -271.6) | pullrod 311.0 mm |
| Coil-over chassis eye | (-47.9, -110.5, -79.0) | **17.5 mm outboard of the team's** (-30.8, …, -75.2) |

Over ±36 mm: transmission angles 13.4° (rod) / 22.9° (damper), limit 30°;
rocker rotation 17.2°, limit 35°; stroke left 10.1 / 10.7 mm. The pullrod is in
tension, 0.833 × the damper force.

Consequences, flagged and not fixed:

- **The MR falls 13.8 %.** The earlier stages rejected concept H's front for -8.4 %
  in 2027. Rising MR here needs the pivot moved (the team's tabs).
- **The coil-over's chassis eye moves 17.5 mm outboard** along its own line. The
  team's central support needs its eyes moved that much, or a longer coil-over.
- **The pullrod mount needs a bracket across the UCA legs**, 50 mm in from the
  ball joint. It is not drawn.

**The coil-over at ride.** The team's model is split into two copies that slide
on its axis (the earlier stages' `build_susp.py` split; the team's file is not
touched): `AMORTECEDOR_CORPO` (top eye, body, reservoir, spring) on the chassis
eye, and `AMORTECEDOR_HASTE` (bottom eye, lower seat, shaft continued 55 mm into
the body) on the rocker eye, 191.2 mm apart. The spring is drawn at its free
length, so it overlaps the lower seat (a display limit, not a clash). The
reservoirs mirror: the left coil-over is turned 180° about its axis, otherwise
its body overlaps the chassis by 80,808 mm³.

Interference (static, ride height): the rocker plates, pullrods and coil-overs
touch nothing but each other's joints, and the plate touches the team's tab by
2 mm³ at the pivot. Not checked: the sweep over wheel travel, the pullrod's rod
ends and bolts (placeholders: Ø 16 mm rod, rod ends not drawn), and the plate's
strength (it keeps the team's 4.76 mm thickness).

## Upright loads (`LOADS/`)

`_gerador/upright_loads_study.py` computes the forces on each upright (left;
the right mirrors X) at the upper ball joint, the lower ball joint and the
tie-rod / toe-link point, plus what the hub brings in (bearing force and
moment) and the caliper torque. Results are in `LOADS/upright_loads.md`, in the
chassis CAD frame, ready to set up the optimisation.

- **Load cases are design values (`design_intent`), typical FSAE**, applied
  with the project's vehicle data (estimates: 315 kg, CG 320 mm, 45 % front,
  LLTD 45 % front, μ 1.4 / 1.5):
  - 1 g static and 3 g bump;
  - 1.5 g braking (every wheel at Fx = 1.5 Fz);
  - acceleration at the rear traction limit (1.09 g);
  - 1.5 g cornering, outer and inner wheel;
  - 1 g braking + 1 g cornering;
  - 0.8 g acceleration + 1 g cornering.
- **No dynamic or safety factor is included**: apply the team's factor.
- **The upper ball joint carries a 3D force.** The spring rod is on the UCA (a
  pullrod at the front), so the UCA's legs are not two-force members. The
  upright is solved with the UBJ as a free 3D force, the two LCA legs and the
  link (6 unknowns, exact). That is why the repo's six-link
  `upright_link_forces` (rod on the upright) is not used here.
- **Check:** the static front pullrod, 1145 N, equals 695 N ÷ MR 0.506 × the
  rocker's rod / damper force ratio 0.833.
- **Assumed: the rear rod also goes on the UCA** (as the 2027 rear, concept H).
  The rear has no rocker yet. If its rod goes on the LCA, the two ball joints
  swap roles.
- **Where the tyre force acts.** (Corrected 2026-12-20: in the rear
  acceleration + cornering case the whole tyre force had been put at the wheel
  centre; now only the traction is, the lateral and vertical forces act at the
  patch. That case's rear LBJ went from 1552 to 2884 N and its bearing moment
  from 0 to 384 N·m; no peak changed.) Braking at the contact patch: the brakes are
  outboard, so the caliper on the upright reacts the brake torque. The upright
  gets that torque through the caliper mounts, not the bearing. Traction at
  the rear wheel centre: the drive is inboard, so the shaft couple goes to the
  chassis. This is why the rear toe link takes 1438 N in acceleration: the
  traction acts at the wheel centre, about 54 mm from the kingpin, against
  the link's 56 mm arm.
- **Scope:** static geometry (ride height), 0 camber and toe, loaded radius
  246 mm, unsprung inertia left out.

Peaks on the upright: front UBJ 2.17 kN (bump), LBJ 2.91 kN (braking +
cornering), tie rod 0.51 kN; rear UBJ 2.66 kN (bump), LBJ 3.06 kN (cornering),
toe link 1.44 kN (acceleration). Brake torque at the caliper: 434 N·m front,
136 N·m rear (1.5 g).

## Design space for the topology optimisation (`TO/`)

`_gerador/design_space_study.py` computes the design space and
`build_design_space.py` builds it in SolidWorks. Both cover the left front and
left rear uprights; the right ones mirror X. Everything is in the chassis frame,
so the parts open in place.

- **Envelope:** stepped cylinders on the spin axis, 5 mm inside the rim's inner
  profile (RODA_ESTRELA sketch "Esboço60": radius 143 mm at the spokes, 146 at
  the wheel centre, 157 / 160 inboard). They run from 110 mm inboard of the
  wheel centre (past the inboard-most joint and its rod end) to 20 mm outboard.
  **The outboard limit is provisional** until the hub, bearings and disc are
  chosen. Volume about 8.5 L front, 8.8 L rear.
- **Keep-outs cut from it.** At each joint: the M8 rod end (Ø 24 housing, 12 mm
  ball, 3 mm gaps; placeholders) with 2 mm swing clearance. Along each wishbone
  leg and the tie rod or toe link: the zone it sweeps relative to the upright,
  over ±36 mm of travel and, at the front, ±38 mm of rack. The poses come from
  DWSolver, with the upright fitted as a rigid body. Steering swings the front
  links about 30° relative to the upright, so their fans are sampled every few
  degrees; the rear links swing 4-5°.
- **Non-design regions** (`NAO_PROJETO`): two clevis ears per joint (Ø 24 x 6 mm,
  placeholders) on the bolt axes below. They lie inside the design space on
  purpose: the optimiser must keep them.
- **Bolt axes.** For each joint, the axis with the lowest axial load (from
  `LOADS/`) among those keeping the rod end's misalignment within 12° over travel
  and steer:

| Joint | Bolt axis | Misalignment | Peak load | Axial load |
|---|---|---|---|---|
| Front UBJ | nearly vertical | 11.9° | 2170 N | **1980 N** |
| Front LBJ | vertical | 8.6° | 2908 N | 17 N |
| Front tie rod | vertical (as built) | 8.5° | 514 N | 32 N |
| Rear UBJ | horizontal, fore-aft | 1.2° | 2660 N | 525 N |
| Rear LBJ | vertical | 4.0° | 3060 N | 8 N |
| Rear toe link | vertical (as built) | 5.9° | 1438 N | 47 N |

**The front upper ball joint is a conflict, flagged and not solved.** Steering
turns the front upright about 30° under the UCA, so the joint's bolt must stay
near the UCA's plane normal (nearly vertical). The front pullrod is on the UCA,
so the vertical spring load goes through that joint: about 2 kN along the bolt,
before any safety factor. Spherical rod ends are weak in that direction. The
options are a joint rated for axial load there (a ball joint, or a spherical
bearing in a housing), or the pullrod's mount moved from the UCA onto the
upright (that changes the rocker and the upright). The rear has no steering, so
its upper joint takes a horizontal bolt with only about 500 N axial.

**Brakes, bearing and hub** (`_gerador/brake_study.py`, `BRAKES/brakes.json`):

- **The team's brake parts** (`BRAKES/`):
  - disc: Ø 200 x 5 mm, flat, 4 x Ø 9 holes on a 75 mm PCD (the hub's bolt
    pattern), Ø 57.5 bore;
  - calipers: floating; the front has two Ø 32 mm pistons, the rear one
    Ø 37 mm. Each is axially mounted by two Ø 7 holes (M6), 57 mm apart at
    the front and 67 mm at the rear.
- **The caliper on the disc** was found by sliding a test disc into each
  caliper's pad slot in SolidWorks, to the deepest position that touches
  nothing, minus 1 mm:

| | Disc mid-plane and centre (caliper frame) | Pad radius | Bolts from the disc centre | Bracket face |
|---|---|---|---|---|
| Front | z -89, y -87 | 87 mm | 50 / 66 mm | 10 mm inboard of the disc mid-plane |
| Rear | z -62, y -85 | 85 mm | 71 mm | 18 mm inboard |

- **Disc mid-plane 15 mm outboard of the wheel centre.** That is the furthest
  outboard that keeps the caliper 5 mm inboard of the wheel's spokes (from
  +43.4 mm): it keeps the hub short and the caliper out of the upright's way.
  A design value; the hub is not designed.
- **Caliper at 150°** (0° ahead, 90° up), front and rear, chosen from a 15°
  scan against the rim, the joint and link keep-outs, and corridors from the
  bearing to each joint:
  - front clear: 15-60° and 120-240°;
  - rear clear: 315-60° and 120-225°;
  - both blocked at 75-105°, where the caliper would sit between the bearing
    and the upper ball joint.

  150° is behind and 30° above the axle, inside the larger clear arc, away
  from the front steering arm, and in the upper half for the bleed screw.
  Change `THETA_DEG` to try another position.
- **The upright's outboard limit** is now the disc's inboard face less 3 mm
  (s = +9.5 mm). The caliper's real body is cut from the design space (140 cm³
  front, 88 cm³ rear). Its two mounting lugs (Ø 16 x 10 mm from the bracket
  face, M6, axial) are non-design regions.
- **Wheel bearing: one SKF 3208 A double-row angular contact bearing**
  (40 x 80 x 30.2), chosen by the designer. The cornering moment (Fy x the
  loaded radius, 455 N·m front and 566 N·m rear at 1.5 g) dominates. Two thin
  bearings would need to be spread apart:

| Option | Peak radial per bearing (front / rear) | s0 = C0 / load |
|---|---|---|
| 2 x 61908 (40x62x12, C0 ≈ 9.8-10 kN) at 47 / 57 mm | 10.8 / 12.1 kN, 9.4 / 10.0 kN | 0.81-1.04 |
| 2 x 7008 CD (40x68x15, C0 ≈ 11 kN) at 47 / 57 mm | as above | 0.91-1.17 |
| **1 x 3208 A (C0 ≈ 36.5 kN), 30 mm wide** | moment carried between its rows | **about 2 (estimate)** |

  C0 values are distributor data, to be confirmed on the SKF datasheet; the
  3208's s0 is an estimate until SKF's calculation is run with the loads below.
- **The seat, as far outboard as the brakes allow:** the bearing's outboard
  face is at s = +2 (front) and +5 (rear), 30.2 mm wide, with a 3 mm Ø 72
  shoulder inboard. A non-design ring (Ø 92, 6 mm wall) surrounds it. At the
  front the caliper bracket (back face at s +5) reaches to about 40 mm from
  the axle, so the front ring stops at s +4.5 and the bearing sits 3 mm
  further inboard. The Ø 80 bore is kept clear out to the outboard limit, for
  the hub. The front caliper's inner M6 hole is 6 mm from the bearing bore.
- **Inboard of the bearing (placeholders):** at the front, the hub's nut and
  washer (Ø 60, to s -45); at the rear, the drive shaft's CV joint (Ø 90,
  from the shoulder inboard).
- **To confirm with the team:** the wheel's mounting face and stud pattern.
  The wheel CAD has 4 x Ø 14.8 holes on a 98 mm circle (M12 studs?), and the
  hub face is taken at s = +77.4, as in the earlier stages. This only affects
  the hub outboard of the disc, not the upright.

**Loads at the caliper and the bearing** (`LOADS/brake_loads.md`). The brake
torque reaches the upright through the caliper bolts, as the pad friction
force at the piston radius. The bearing passes the tyre force minus that force
(the pads pull the disc one way, the road pushes the tyre the other):

| 1.5 g braking | Brake torque | Pad force | Per M6 bolt | Bearing force |
|---|---|---|---|---|
| Front | 434 N·m | 4992 N | 4320 N | 5.3 kN (the tyre force is 2.1 kN) |
| Rear | 136 N·m | 1598 N | 1054 N | 1.7 kN |

The rear's caliper peak is in braking + cornering: 2851 N pad force, 1880 N
per bolt. With the joint forces of `upright_loads.md`, the joints, bearing and
caliper bolts balance on every case (residual 0.2 N, rounding). These are the
loads to apply in the optimisation.

**Bearing loads** at the bearing's centre are in `LOADS/brake_loads.md`
(last column), ready for SKF's calculation:

- front peak moment 439 N·m (1.5 g cornering, with 2.2 kN radial and 1.85 kN
  axial); front peak force 5.3 kN (1.5 g braking);
- rear peak moment 551 N·m (1.5 g cornering, 2.8 kN radial and 2.3 kN axial);
  rear peak force 3.0 kN (braking + cornering).

**Still placeholders:** the hub itself (drawn as clearances only), the rear CV
joint's size, the hub nut, and the M8 rod-end and clevis sizes.

Check (`MONT_TO.SLDASM`, with the wheels, discs and calipers in place): the
design spaces clear the wheels, discs, calipers, tie rods and toe links. They touch only the placeholder wishbone bars, by 38-178 mm³, at
the joints: those bars run to the joint centre, where the real part is a
rod-end shank.

To set up the optimisation:

- loads from `LOADS/upright_loads.md` at the joint centres (the clevis bolt
  axes above), the tyre force and moment at the bearing seat, and the brake
  torque at the caliper mounts;
- a support that keeps the load set in equilibrium;
- the team's safety factor;
- a stiffness target (for example camber and toe change at the contact patch).

## Topology optimisation setup (`TO/TO_SETUP.md`)

`_gerador/to_setup.py` writes the setup sheet from the design space and the
load files: `TO/TO_SETUP.md` (to read) and `TO/to_setup.json` (to script from).
The designer's inputs:

- **safety factor 1.5** on the quasi-static loads;
- **welded steel**, AISI 4130 or 1020 (typical handbook values, with a note on
  the weaker zone near the welds);
- **camber change at most 0.10°** under the 1.5 g cornering case, at the
  unfactored loads. Where only displacements can be constrained, the proxy is
  a relative Z displacement across the 3208's faces of at most 0.053 mm.

**Supports are the real joints:** the UBJ in X, Y and Z, each LCA leg along
its line, and the link along its line. That is six constraints, statically
determinate, so the reactions must equal the joint forces of
`LOADS/upright_loads.md` (× 1.5). This makes a built-in check of the model.

**Applied loads per case:** the bearing seat's force and moment (at the
bearing's centre, coupled to the Ø 80 bore) and the two caliper bolts'
forces. Objective: the stiffest layout (minimum weighted compliance, all
cases) within a mass budget, with the stress and camber constraints; see the
next section for why not minimum mass.

After the load correction above, the rear UBJ's bolt axis was re-optimised
(about 6°): its axial load is 525 N, with 1.2° of misalignment. The design
space was rebuilt with the new axis.

## Topology optimisation result (`TO/TO_RESULT.md`, 2026-12-21)

`_gerador/to_run.py` runs the set-up above in OptiStruct 2026.1, headless, on
this machine, and writes `TO/TO_RESULT.md`, `TO/to_result.json`,
`TO/RESULT_<FL,RL>.stl` (the smoothed iso-surface, chassis frame, mm) and
`TO/RESULT_<FL,RL>.png`. The solver files (GBs) go to `TO/run/`, which git
ignores.

```powershell
& .venv\Scripts\python.exe "Xasis 35\_gerador\to_run.py" --h 4 --corners FL RL --nt 8
```

`--skip-opt` re-thresholds and re-verifies the last densities; `--restart`
continues an interrupted run from them (OptiStruct writes `*_rst<it>.*`).
Two runs in parallel on this 8 GB machine crashed MUMPS once (ERROR 3423):
run the corners one after the other.

| | FL | RL |
|---|---|---|
| Converged | iteration 57 | iteration 52 |
| Mass, thresholded (density ≥ 0.3), steel | 1.56 kg (0.88 design + 0.68 fixed) | 1.55 kg (0.88 + 0.68) |
| von Mises, structure (away from the bolt / bearing ties), worst case × 1.5 | 84 MPa (brake + corner) | 150 MPa (bump 3 g) |
| Camber change, 1.5 g cornering, unfactored | 0.023° | 0.034° |
| Joint forces vs `LOADS/upright_loads.json` × 1.5 | within 0.5 N | within 0.2 N |

Limits: 210 MPa (1020) and 0.10°. The 231 MPa front peak is at the caliper
lug's RBE tie (a point-load singularity), not in the structure.

**Front toe link (the tie-rod clevis) on one ear:** at density 0.3 only one
of its ears joins the body; the other joins only at about 0.1. The optimiser
carries the tie rod's load (at most 905 N × 1.5) through one ear with the bolt
in bending. Designer's call: a second ear (double shear) or a single-shear
mount sized for it.

How the model got here (each was a wrong answer first):

- **The STEP copies held only curves.** SolidWorks' STEP preference was "3D
  curves", and its STL export moved each part to positive space.
  `build_design_space.py` now forces solids / AP214 / untranslated mm for the
  export, writes STEP + Parasolid `.x_t` + STL, and restores the user's
  preferences (`--export` re-exports without rebuilding).
- **The leg and link supports first used local coordinate systems**, and the
  reactions did not satisfy statics. They are now stiff pinned rods (CROD)
  along each line to a grounded node; the reactions then match the load study.
- **A rigid RBE2 across a clevis let the optimiser drop an ear for free.**
  Each clevis bolt is now an Ø 8 beam (CBAR) from each ear to the joint centre.
- **Minimum mass did not give a part.** It left a 1.2 % grey truss (no
  element above density 0.6), thinner than 4 mm voxels resolve, and the rear
  run lost a load path (ERROR 312). The objective is now minimum weighted
  compliance with the design volume ≤ 2 % (`--volfrac`, a mass budget: design
  intent, not a computed value; it needs `MINDENS` below a third of it).

The result is a load-path map, not a part: rebuild it as a weldment over the
STL, then check that part with its own static run and the welds in fatigue.
That weldment is the next section.

## Fabricated uprights (`MANGAS/UPRIGHTS.md`, 2026-12-21)

The optimised shape redrawn as something to cut, fold and weld: two folded 3 mm
side plates, 3 mm flanges between them, a turned bearing housing, a 10 mm
caliper plate and 6 mm ears. `UPRIGHTS.md` has the results per load case, the
list of pieces and the open points.

| | Front | Rear | Limit |
|---|---|---|---|
| Mass, each | 1.93 kg | 2.29 kg | - |
| Worst von Mises away from the holes, loads x 1.5 | 202 MPa | 191 MPa | 210 MPa |
| Same, at the welds, read clear of the sharp corners | 147 MPa | 160 MPa | 210 MPa |
| Weld fatigue, worst-case swings, root inspected | 111,000 | 173,000 | 100,000 (our assumption) |
| Camber change, 1.5 g cornering, unfactored | 0.045° | 0.037° | 0.10° |

**The weld roots must be inspected**: without that the fatigue class drops and the
lives fall to 14,000 and 23,000 swings. The front's 202 MPa is a sharp corner where
the lower plate meets the housing; it grows with a finer mesh, so the welds are
judged by the stress extrapolated from outside the corner. Caliper bolts: M6 class
8.8 (93 % used at the front); a stronger bolt fully tightened would overload the
thread. The bearing needs a retaining compound outboard. Buckling
is far away (load factor above 100) and the bare upright's first mode is at 258 Hz
front, 299 Hz rear.

```powershell
& .venv\Scripts\python.exe -I "Xasis 35\_gerador\build_upright.py"              # the four parts (about 2 min)
& .venv\Scripts\python.exe -I "Xasis 35\_gerador\build_upright.py" --assembly   # MONT_UPRIGHTS + interferences
& .venv\Scripts\python.exe "Xasis 35\_gerador\check_upright.py" --fit --fea --size 2.2
& .venv\Scripts\python.exe "Xasis 35\_gerador\simulate_upright.py" --extra        # buckling, natural frequencies (15 min)
& .venv\Scripts\python.exe "Xasis 35\_gerador\simulate_upright.py" --fine 1.7     # the results quoted here (12 min)
& .venv\Scripts\python.exe "Xasis 35\_gerador\simulate_upright.py" --fine 1.7 --gather
& .venv\Scripts\python.exe "Xasis 35\_gerador\fatigue_upright.py"                # weld fatigue, from the 1.7 mm run
& .venv\Scripts\python.exe "Xasis 35\_gerador\fasteners_upright.py"              # caliper bolts, bearing retention
& .venv\Scripts\python.exe "Xasis 35\_gerador\simulate_upright.py" --fine 1.7 --report
```

To change the design, edit the outlines in `upright_weldment.py` (upright frame:
s outboard, f rearward, v up, origin at the wheel centre) and run the three
again. What the checks caught on the way:

- **The rear side plates hardly touched the round housing**, because the CV
  joint keeps them 45.5 mm off the axis: 0.165° of camber change and 630 MPa.
  A ring plate at each end of the housing fixed it.
- **The lower ball-joint foot was too narrow** for braking (476 MPa), so it was
  widened.
- **The front tie-rod ears ended square on the side plate** (238 MPa at a sharp
  corner), so they now flare into it. The caliper plate (208 MPa) now runs on into
  the housing instead of ending on it: 137 MPa.
- **The rear toe-link ears' weld was too short-lived** (76,000 swings), so the
  side plate is wider there.
- **A 0.3 µm rounding error left a film of metal across the bearing bore.** The
  positions are now rounded, and the check stops on flat elements.

Differences from the optimisation's inputs: the vertical clevis bolts are square
to their plates, so 1.5° (the camber) off the studied axes; the rear housing is
Ø 94 instead of Ø 92.

## Where the work goes

- Surveys of `Xasis 35.SLDPRT` (`Survey chassis CAD.bat`, or
  `scripts/survey_chassis.py`) write to `projects/cad/`, like Xasis 33.3's.
- VD Studio projects and variants go in `projects/`; concept studies go in
  `projects/rocker_concepts/`.
- SolidWorks assemblies built on this chassis go here; their builder scripts in `_gerador/`.
