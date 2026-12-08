# Xasis 35: new chassis and suspension points (baseline from 2026-12-08)

The inputs for the rework onto the new chassis. They replace `Xasis 33.3`
(`MONT_CHASSI_SUSP_MOTOR/`) and the pick-ups that the concepts in
`Ultimos conceitos/` and `projects/rocker_concepts/` were built on. Those stay
as they are, for reference.

| File | What it is | Source |
|---|---|---|
| `Xasis 35.SLDPRT` | New chassis part (received 2026-12-08) | `cad` |
| `relatorio_pontos_suspensao.pdf` | Suspension points report: four wishbones (outer point + two inboard pivots each) and the two wheel centres, left side; the right side is mirrored | as given by its author |
| `pdf_report_suspension_points.SLDPRT` | The report's points sketched in SolidWorks (made 2026-12-07, moved here from `projects/cad/`) | derived from the PDF |

The VD Studio project with these points stays with the other projects (VD Studio
looks for projects there): `projects/FSAE_2027_pdf_report_points.vdproj.json`.

## The report's frame is not ISO 8855

The PDF uses its own axes. Convert before typing any number into vdcore or
VD Studio:

| PDF | Meaning | ISO 8855 (this repo) |
|---|---|---|
| X | lateral, + to the car's **left** | y |
| Y | longitudinal, + to the **rear** | -x |
| Z | up, Z = 0 "ground" | z |

`FSAE_2027_pdf_report_points.vdproj.json` applies x = -Y_pdf - 120.4 and
z = Z_pdf + 75, which puts the front wheel centre at x = 0.6, z = 246. Check
those two offsets before relying on that project. The PDF puts the wheel
centres at Z = 171 mm, which is a short loaded radius for its own "Z = 0 is the
ground".

## What the report does not give

As the PDF says itself (§8): no upright / ball-joint details beyond the wishbone
tips, no tie rods or toe links, no wheel offset, no pushrod or damper points.
Those are still design values (`design_intent`) or come from the chassis CAD.

## Where the work goes

- Surveys of `Xasis 35.SLDPRT` (`Survey chassis CAD.bat`, or
  `scripts/survey_chassis.py`) write to `projects/cad/`, like Xasis 33.3's.
- VD Studio projects and variants go in `projects/`; concept studies go in
  `projects/rocker_concepts/`.
- SolidWorks assemblies built on this chassis go here, in subfolders.
