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
| `DIRECAO/Cremalheira.SLDPRT` | The team's rack bar (from Downloads, 2026-10-17) | team CAD |
| `DIRECAO/steering.json`, `DIRECAO/BARRAS.SLDPRT` | The chosen rack station, tie-rod points, and the two tie rods | `_gerador/rack_study.py` |
| `MONT_XASIS35_SUSP_PDF.SLDASM` | Xasis 35 with `SUSP_PDF`, four wheels, the `SUSP_DIA` parts, the four uprights, the rack and the tie rods, all fixed | built |
| `_gerador/build_pdf_suspension.py` | Builds the last two through SolidWorks | |

The VD Studio project with these points stays with the other projects (VD Studio
looks for projects there): `projects/FSAE_2027_pdf_report_points.vdproj.json`.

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
edited. Not drawn yet: **the steering arm and the rear toe-link arm** (the
PDF has no tie-rod or toe-link point; the front steering arm is now drawn, see
below), the hub, the brake disc and the caliper.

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

Built parts: a Ø 20 mm steering arm from the kingpin (40 mm up) to the tie-rod
outer point on each front upright, with a Ø 24 mm eye there, and Ø 16 mm tie
rods in `BARRAS.SLDPRT`. These are placeholders like the rest. No rack housing
or pinion is drawn, and the pinion side of the bar is not set. Interference:
the rack, the tie rods and the arms touch only each other, at their joints.

## Where the work goes

- Surveys of `Xasis 35.SLDPRT` (`Survey chassis CAD.bat`, or
  `scripts/survey_chassis.py`) write to `projects/cad/`, like Xasis 33.3's.
- VD Studio projects and variants go in `projects/`; concept studies go in
  `projects/rocker_concepts/`.
- SolidWorks assemblies built on this chassis go here; their builder scripts in `_gerador/`.
