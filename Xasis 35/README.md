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
| `MONT_XASIS35_SUSP_PDF.SLDASM` | Xasis 35 with `SUSP_PDF` and four wheels on it, all fixed | built |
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

## Where the work goes

- Surveys of `Xasis 35.SLDPRT` (`Survey chassis CAD.bat`, or
  `scripts/survey_chassis.py`) write to `projects/cad/`, like Xasis 33.3's.
- VD Studio projects and variants go in `projects/`; concept studies go in
  `projects/rocker_concepts/`.
- SolidWorks assemblies built on this chassis go here; their builder scripts in `_gerador/`.
