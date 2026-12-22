// The slides of build_upright_deck.js.
module.exports = ({ R, EX, MESH, RL22, EAR, setup }) => ({ build: ({ pres, C, add, pic, txt, stat, list, bar, card, cap, axis }) => {
  const K = ["static_1g", "bump_3g", "braking_1.5g", "acceleration", "cornering_1.5g_outer", "cornering_1.5g_inner", "brake1g_corner1g_outer", "accel0.8g_corner1g_outer"];
  const NAME = { "static_1g": "Standing still", "bump_3g": "3 g bump", "braking_1.5g": "Braking 1.5 g", "acceleration": "Acceleration 1.09 g", "cornering_1.5g_outer": "Cornering 1.5 g, outer",
    "cornering_1.5g_inner": "Cornering 1.5 g, inner", "brake1g_corner1g_outer": "Brake 1 g + corner 1 g", "accel0.8g_corner1g_outer": "Accel 0.8 g + corner 1 g" };
  const FILE = { "static_1g": "static_1g", "bump_3g": "bump_3g", "braking_1.5g": "braking_1", "acceleration": "acceleration", "cornering_1.5g_outer": "cornering_1", "cornering_1.5g_inner": "cornering_1_inner",
    "brake1g_corner1g_outer": "brake1g_corner1g_outer_corner", "accel0.8g_corner1g_outer": "accel0_corner" };
  Object.keys(NAME).forEach(k => { NAME[k] = NAME[k].replace(/ g\b/g, "\u00a0g").replace(/corner (?=1)/, "corner\u00a0"); });
  const vm = (c, k) => { const x = R[c].cases[k].vm_max_away, r = Math.round(x); return x % 1 === 0.5 && r % 2 ? r - 1 : r; }, SF = setup.safety_factor, LIM = setup.stress_limit_MPa;
  const UN = "cornering_1.5g_outer (unfactored)", cam = c => Math.abs(R[c].cases[UN].camber_deg).toFixed(3) + "°";
  const worst = c => Math.max(...K.map(k => vm(c, k)));
  // the front's worst value away from the tie-rod ear's sharp corner
  const rest = Math.max(...K.flatMap(k => R.FL.cases[k].spots.filter(q => Math.hypot(q[1] + 28, q[2] + 36, q[3] + 81) > 6).map(q => q[0])));
  const f1 = x => x.toFixed(1), len = v => Math.hypot(...v);

  // ---- cover
  pres.addSection({ title: "Summary" });
  let s = pres.addSlide({ masterName: "COVER", sectionTitle: "Summary" });
  s.addText("Welded uprights: simulation results", { placeholder: "title" });
  s.addText("Xasis 35, front and rear\nPUCPR Racing, 21 December 2026", { placeholder: "body" });
  s.addImage({ path: require("path").join(__dirname, "..", "TO", "run", "img", "logo.png"), x: 0.7, y: 0.7, w: 0.88, h: 1.1, altText: "PUCPR Racing shield" });
  pic(s, "FL_corner_iso", 6.3, 0.5, 3.2, 6.5, "Front upright, stress in 1.5 g cornering");
  pic(s, "RL_corner_iso", 9.7, 0.5, 3.2, 6.5, "Rear upright, stress in 1.5 g cornering");

  // ---- summary
  s = add("Summary", "The rear passes; the front has one corner over the limit",
    "Stress is von Mises at the surface with the loads multiplied by 1.5, leaving out 3 mm round the bolt holes and the bearing seat. Camber is at the real 1.5 g cornering load. The limits are the yield strength of AISI 1020 and the 0.10 degree target.");
  [["FL", "Front", 0.6], ["RL", "Rear", 6.8]].forEach(([c, n, x]) => {
    card(s, x, 1.45, 5.9, 3.85);
    pic(s, c === "FL" ? "FL_brake1g_corner1g_outer_corner" : "RL_corner_iso", x + 0.2, 1.6, 1.9, 3.55, `${n} upright in its worst load case`);
    txt(s, `${n}, ${R[c].mass_kg.toFixed(2)} kg`, x + 2.35, 1.6, 3.4, 0.4, { fontSize: 20, bold: true });
    const v = worst(c);
    stat(s, `${v} MPa`, c === "FL" ? `at one sharp corner; ${rest} MPa elsewhere, limit ${LIM.toFixed(0)} MPa` : `highest stress, limit ${LIM.toFixed(0)} MPa`, x + 2.35, 2.0, 3.4, v > LIM ? C.accent1 : C.text1);
    stat(s, cam(c), `camber change, limit ${setup.camber_max_deg.toFixed(2)}°`, x + 2.35, 3.5, 3.4);
  });
  txt(s, [{ text: "Not covered: ", options: { bold: true } }, { text: "weld strength and fatigue, the M6 caliper threads, kerb strikes and crash loads. The parts are not ready to cut until the tie-rod arm weld and the caliper mounting are settled." }], 0.6, 5.6, 12.1, 0.9, { fontSize: 18 });

  // ---- model
  pres.addSection({ title: "Model" });
  s = add("Model", "The upright is held at its joints and loaded through the hub");
  pic(s, "FL_setup", 0.6, 1.45, 3.2, 4.9, "Front upright: joints in blue, loaded surfaces in orange");
  pic(s, "RL_setup", 3.9, 1.45, 3.2, 4.9, "Rear upright: joints in blue, loaded surfaces in orange");
  cap(s, "Front", 0.6, 6.42, 3.2, { align: "center" }); cap(s, "Rear", 3.9, 6.42, 3.2, { align: "center" });
  const dot = (y, col, h, t) => { s.addShape(pres.ShapeType.ellipse, { x: 7.6, y: y + 0.05, w: 0.28, h: 0.28, fill: { color: col }, line: { type: "none" }, objectName: h }); txt(s, h, 8.05, y, 4.6, 0.4, { fontSize: 18, bold: true }); txt(s, t, 8.05, y + 0.4, 4.65, 0.85); };
  dot(1.5, C.accent2, "Held", "Upper and lower ball joints, and the tie rod (front) or toe link (rear)");
  dot(2.85, C.accent1, "Loaded", "Bearing seat takes the tyre force and moment; the two caliper bolts take the brake force");
  txt(s, "Finite element model", 8.05, 4.25, 4.6, 0.4, { fontSize: 18, bold: true });
  list(s, [`${(R.FL.tetras / 1000).toFixed(0)}k (front) and ${(R.RL.tetras / 1000).toFixed(0)}k (rear) second-order tetrahedra, ${R.FL.size_mm} mm`, "AISI 1020 steel, yield 210 MPa, linear elastic", "All pieces joined as solid metal: the welds themselves are not modelled"], 8.05, 4.68, 4.65, 1.8);

  // ---- loads
  s = add("Model", "Eight load cases, solved with the loads multiplied by 1.5", "The table gives the real loads. The solver used them times 1.5. The braking force at the bearing is larger than the tyre force because the pads also pull on the disc.");
  const hd = t => ({ text: t, options: { bold: true, color: C.background1, fill: { color: C.text1 }, align: t === "Load case" ? "left" : "right" } });
  const rows = [["Load case", "Front force, kN", "Front moment, N·m", "Front caliper bolt, kN", "Rear force, kN", "Rear moment, N·m", "Rear caliper bolt, kN"].map(hd)];
  K.forEach((k, i) => { const r = [NAME[k]]; ["FL", "RL"].forEach(c => { const a = setup.corners[c].cases[k].applied_unfactored; const b = Math.max(len(a.caliper_bolt_1.force_N), len(a.caliper_bolt_2.force_N));
      r.push(f1(len(a.bearing_seat.force_N) / 1000), (len(a.bearing_seat.moment_Nmm) / 1000).toFixed(0), b > 1 ? f1(b / 1000) : "0"); });
    rows.push(r.map((t, j) => ({ text: t, options: { align: j ? "right" : "left", fill: { color: i % 2 ? C.background2 : C.background1 } } }))); });
  s.addTable(rows, { x: 0.6, y: 1.5, w: 12.1, colW: [3.1, 1.4, 1.6, 1.6, 1.4, 1.5, 1.5], fontSize: 14, color: C.text1, rowH: [0.6, ...K.map(() => 0.42)], valign: "middle", border: { type: "none" }, objectName: "Load cases" });
  txt(s, "Force and moment at the bearing seat and the force on the more loaded bolt, before the 1.5 factor. Each load is the resultant.", 0.6, 5.75, 12.1, 0.6, { fontSize: 14, color: C.text2 });

  // ---- grids
  const grid = (c, sec, t) => { const g = add(sec, t, "All eight cases on the same colour scale, loads times 1.5. Magenta is above 210 MPa; it only appears round the caliper bolt holes.");
    K.forEach((k, i) => { const x = 0.6 + (i % 4) * 3.05, y = 1.3 + Math.floor(i / 4) * 2.75;
      pic(g, `${c}_${FILE[k]}`, x, y, 1.45, 2.5, `${NAME[k]}: stress`);
      txt(g, NAME[k], x + 1.5, y + 0.55, 1.45, 0.75, { fontSize: 14, valign: "bottom" });
      txt(g, `${vm(c, k)} MPa`, x + 1.5, y + 1.35, 1.45, 0.4, { fontSize: 20, bold: true, color: vm(c, k) > 0.97 * LIM ? C.accent1 : C.text1 }); });
    bar(g, 9.0, 6.93 - 0.02); return g; };

  // ---- front
  pres.addSection({ title: "Front" });
  grid("FL", "Front", "Front: braking and cornering are what load it");
  s = add("Front", "Front braking: the stress peaks at the caliper plate", "Whole part on the left, the caliper plate enlarged on the right. The bolt load enters the model through a few nodes at each hole, so the magenta ring is not a reliable value.");
  pic(s, "FL_brake_iso_out", 0.6, 1.4, 2.9, 5.0, "Front upright in braking");
  pic(s, "FL_brake_close_iso_out", 3.7, 1.4, 5.0, 5.0, "Caliper plate in braking, enlarged");
  stat(s, `${vm("FL", "braking_1.5g")} MPa`, "at the corners where the plate meets the side plate and housing", 9.1, 1.35, 3.6, C.accent1);
  list(s, ["Each caliper bolt pulls with up to 4.4 kN, 6.6 kN with the 1.5 factor", `${Math.round(R.FL.cases["braking_1.5g"].vm_max)} MPa shows at the bolt holes (magenta). The load enters the model there, so check the M6 threads by hand`, "The rest of the part is lightly loaded"], 9.1, 3.05, 3.6, 3.2);
  bar(s, 9.1, 6.2);

  s = add("Front", "One corner of the tie-rod arm goes over the limit", "Case: 1 g braking plus 1 g cornering, loads times 1.5. Same part and loads, only the element size changes. A peak that keeps rising at a sharp inside corner has no true value in a linear model; the average within 3 mm is what stays the same.");
  pic(s, "FL_ear_22", 0.6, 1.4, 3.0, 3.0, "Tie-rod ear corner, 2.2 mm mesh"); pic(s, "FL_ear_17", 3.8, 1.4, 3.0, 3.0, "Tie-rod ear corner, 1.7 mm mesh");
  cap(s, `2.2 mm mesh: ${EAR[1].peak} MPa`, 0.6, 4.45, 3.0, { align: "center" }); cap(s, `1.7 mm mesh: ${EAR[2].peak} MPa`, 3.8, 4.45, 3.0, { align: "center" });
  bar(s, 2.1, 5.0);
  const cat = MESH.map(p => `${p.size_mm.toFixed(1)} mm`);
  s.addChart(pres.charts.LINE, [
    { name: "Tie-rod arm corner", labels: cat, values: EAR.map(e => e.peak) },
    { name: "Average within 3 mm of it", labels: cat, values: EAR.map(e => e.mean_3mm) },
    { name: "Caliper plate, braking", labels: cat, values: MESH.map(p => Math.round(p.cases["braking_1.5g"].vm_max_away)) },
    { name: "Limit", labels: cat, values: MESH.map(() => LIM) }],
    { ...axis, x: 7.0, y: 1.3, w: 5.8, h: 4.1, chartColors: [C.accent1, C.accent4, C.accent2, C.accent5], lineSize: 2.5, lineDataSymbolSize: 8, valAxisMinVal: 50, valAxisMaxVal: 250, valAxisMajorUnit: 50, showLegend: true, legendPos: "b",
      showTitle: true, title: "Stress (MPa) against element size", titleFontFace: "+mn-lt", titleFontSize: 14, titleColor: C.text1, altText: "Stress against element size" });
  list(s, [`The corner is perfectly sharp in the model, so its stress grows with a finer mesh. Within 3 mm the average stays at ${EAR[2].mean_3mm} MPa`, "It is where the weld goes: give it a fillet or run-out and check it in fatigue", `The caliper plate settles just under the limit: ${MESH.map(p => Math.round(p.cases["braking_1.5g"].vm_max_away)).join(", ")} MPa`], 0.6, 5.55, 12.1, 1.3, { fontSize: 15 });

  s = add("Front", "Front cornering: the upper arm bends, camber moves " + cam("FL"), "Left: stress with loads times 1.5. Right: displacement of the same case, drawn 150 times larger than real. The red lines are the shape at rest.");
  pic(s, "FL_corner_iso", 0.6, 1.4, 3.3, 4.8, "Front upright in cornering, stress"); bar(s, 0.75, 6.3);
  pic(s, "FL_corner_shape", 4.6, 1.4, 3.5, 4.8, "Front upright in cornering, deflection drawn 150 times larger"); bar(s, 5.0, 6.3, "viridis", ["0", "deflection", "0.125 mm"]);
  stat(s, `${vm("FL", "cornering_1.5g_outer")} MPa`, "where the lower plate meets the housing (side-plate bends: " + Math.round(R.FL.cases["cornering_1.5g_outer"].spots[1][0]) + " MPa)", 9.1, 1.35, 3.6);
  stat(s, cam("FL"), "camber change at the real 1.5 g load", 9.1, 2.95, 3.6);
  list(s, ["The tyre's side force tries to roll the wheel, so the arm above the hub bends most", "Shape drawn 150× larger; red lines show it at rest"], 9.1, 4.65, 3.6, 1.8);

  // ---- rear
  pres.addSection({ title: "Rear" });
  grid("RL", "Rear", "Rear: cornering is the hardest case");
  s = add("Rear", "Rear cornering: under the limit and stiffer than the front", `The peak is ${vm("RL", "cornering_1.5g_outer")} MPa here and was ${Math.round(RL22.cases["cornering_1.5g_outer"].vm_max_away)} on the 2.2 mm mesh, so it has settled.`);
  pic(s, "RL_corner_iso", 0.6, 1.4, 3.3, 4.8, "Rear upright in cornering, stress"); bar(s, 0.75, 6.3);
  pic(s, "RL_corner_shape", 4.6, 1.4, 3.5, 4.8, "Rear upright in cornering, deflection drawn 150 times larger"); bar(s, 5.0, 6.3, "viridis", ["0", "deflection", "0.125 mm"]);
  stat(s, `${vm("RL", "cornering_1.5g_outer")} MPa`, "at the bends of the side plates, above the hub", 9.1, 1.35, 3.6);
  stat(s, cam("RL"), "camber change at the real 1.5 g load", 9.1, 2.95, 3.6);
  list(s, [`Settled: ${Math.round(RL22.cases["cornering_1.5g_outer"].vm_max_away)} MPa on the 2.2 mm mesh, ${vm("RL", "cornering_1.5g_outer")} on the 1.7 mm one`, "Shape drawn 150× larger; red lines show it at rest"], 9.1, 4.65, 3.6, 1.8);
  s = add("Rear", "Acceleration pushes the rear hub forward and loads the toe link");
  pic(s, "RL_accel_iso", 0.6, 1.4, 3.6, 4.8, "Rear upright in acceleration, stress"); bar(s, 0.75, 6.3);
  pic(s, "RL_accel_shape", 4.6, 1.4, 3.8, 4.8, "Rear upright in acceleration, deflection drawn 150 times larger"); bar(s, 5.0, 6.3, "viridis", ["0", "deflection", "0.15 mm"]);
  stat(s, `${vm("RL", "acceleration")} MPa`, "where the upper and toe-link ears join the side plates", 9.1, 1.35, 3.6);
  stat(s, (Math.abs(R.RL.cases.acceleration.toe_deg) / SF).toFixed(3) + "°", "toe change per side at the real load", 9.1, 2.95, 3.6);
  list(s, ["This is the largest toe change of the rear cases", "No toe limit has been set yet: the team should choose one"], 9.1, 4.65, 3.6, 1.8);

  // ---- stiffness, buckling, vibration
  pres.addSection({ title: "Stiffness and stability" });
  s = add("Stiffness and stability", "Camber stays under half the limit; toe moves up to " + Math.max(...K.flatMap(k => ["FL", "RL"].map(c => Math.abs(R[c].cases[k].toe_deg) / SF))).toFixed(3) + "°", "Linear results divided by the 1.5 load factor, so these are the real loads. Upright only: wishbones, rod ends and the bearing add their own flex.");
  const big = ["braking_1.5g", "acceleration", "cornering_1.5g_outer", "brake1g_corner1g_outer", "accel0.8g_corner1g_outer"], S2 = { "braking_1.5g": "Braking", "acceleration": "Accel", "cornering_1.5g_outer": "Cornering", "brake1g_corner1g_outer": "Brake + corner", "accel0.8g_corner1g_outer": "Accel + corner" };
  const mk = (q, t, x) => s.addChart(pres.charts.BAR, ["FL", "RL"].map(c => ({ name: c === "FL" ? "Front" : "Rear", labels: big.map(k => S2[k]), values: big.map(k => +(Math.abs(R[c].cases[k][q]) / SF).toFixed(3)) })),
    { ...axis, x, y: 1.35, w: 6.0, h: 4.3, barDir: "col", chartColors: [C.accent1, C.accent2], valAxisMinVal: 0, valAxisMaxVal: 0.1, valAxisMajorUnit: 0.02, valAxisLabelFormatCode: "0.00", barGapWidthPct: 60, showValue: true, dataLabelPosition: "outEnd", dataLabelFormatCode: "0.000",
      ...{ dataLabelFontSize: 11 }, showLegend: true, legendPos: "b", showTitle: true, title: t, titleFontFace: "+mn-lt", titleFontSize: 14, titleColor: C.text1, altText: t });
  mk("camber_deg", "Camber change at the real load, degrees (limit 0.10)", 0.5); mk("toe_deg", "Toe change per side at the real load, degrees", 6.7);
  txt(s, "Size only, signs dropped. This is the upright alone: wishbones, rod ends and bearing add their own flex on the car.", 0.6, 5.85, 12.1, 0.6, { fontSize: 14, color: C.text2 });

  const bf = c => Math.min(...Object.values(EX[c].buckling_factor).map(v => v[0]));
  s = add("Stiffness and stability", "The thin plates yield long before they buckle", "Linear buckling of the four most stressed cases per corner. The colours show the shape of the first buckling mode, not a real displacement. A hand check with flat-plate formulas gives 20 to 95 for the front side plate.");
  [["FL", "Front", 0.6], ["RL", "Rear", 4.6]].forEach(([c, n, x]) => { pic(s, `${c}_buckle_iso`, x, 1.4, 3.6, 4.7, `${n}: first buckling shape`); cap(s, `${n}, first buckling shape`, x, 6.25, 3.6, { align: "center" }); });
  stat(s, `${Math.floor(bf("FL"))}×`, "front: load factor to buckle, on top of the 1.5", 9.1, 1.35, 3.6);
  stat(s, `${Math.floor(bf("RL"))}×`, "rear: the same", 9.1, 2.85, 3.6);
  list(s, ["Lowest of the four most stressed cases per corner", "A hand estimate for the front side plate gives 20 to 95×: lower, same conclusion", "Shapes only, drawn much larger than real"], 9.1, 4.3, 3.6, 2.2);

  s = add("Stiffness and stability", "The first vibration modes are well above wheel speed", "Bare upright held at its joints, no wheel, hub, disc or caliper mass. Those masses will lower the frequencies, so do not quote them for the assembled corner. Wheel speed: 100 km/h with a 252.6 mm tyre radius.");
  [["FL", "Front", 0.6], ["RL", "Rear", 4.6]].forEach(([c, n, x]) => { pic(s, `${c}_mode1_iso`, x, 1.4, 3.6, 4.7, `${n}: first vibration shape`); cap(s, `${n}, ${Math.round(EX[c].frequencies_Hz[0])} Hz`, x, 6.25, 3.6, { align: "center" }); });
  const hz = EX, h = (v, i) => ({ text: String(v), options: { align: i ? "right" : "left" } });
  s.addTable([["Mode", "Front, Hz", "Rear, Hz"].map((t, i) => ({ text: t, options: { bold: true, color: C.background1, fill: { color: C.text1 }, align: i ? "right" : "left" } })), ...[0, 1, 2, 3].map(i => [i + 1, Math.round(hz.FL.frequencies_Hz[i]), Math.round(hz.RL.frequencies_Hz[i])].map(h))],
    { x: 9.1, y: 1.5, w: 3.6, colW: [1.0, 1.3, 1.3], fontSize: 14, color: C.text1, rowH: 0.38, border: { type: "none" }, objectName: "Natural frequencies" });
  list(s, [`The wheel turns ${(100 / 3.6 / (2 * Math.PI * 0.2526)).toFixed(0)} times a second at 100 km/h`, "Bare upright, no wheel or brake mass: the real corner will be lower", "Shapes only, drawn much larger than real"], 9.1, 3.8, 3.6, 2.6);

  // ---- next
  pres.addSection({ title: "Next steps" });
  s = add("Next steps", "Fix two front details and check the welds before cutting");
  pic(s, "FL_ear_17", 0.6, 1.4, 4.2, 2.45, "Tie-rod arm corner, brake plus corner"); pic(s, "FL_brake_close_iso_rear", 0.6, 4.0, 4.2, 2.6, "Caliper plate in braking, seen from the rear");
  const st = [["Fix the front tie-rod arm and caliper plate", "Add run-out to the ear, thicken or radius the plate, then run again"], ["Size the welds", "Static strength and fatigue, starting with the tie-rod arm corner"],
    ["Check the M6 caliper bolts", "Thread strength in 10 mm of 1020 steel, or change to through bolts"], ["Hold the bearing outboard", "Keeper plate or retaining compound: there is no room for a circlip"], ["Confirm the bought parts", "Ball joint taper, CV joint, hub nut and rod ends are still estimates"]];
  st.forEach(([a, b], i) => { const y = 1.45 + i * 1.0;
    s.addText(String(i + 1), { shape: pres.ShapeType.ellipse, x: 5.4, y: y + 0.04, w: 0.5, h: 0.5, fill: { color: i ? C.text1 : C.accent1 }, color: C.background1, bold: true, fontSize: 16, align: "center", valign: "middle", margin: 0, objectName: `Step ${i + 1}` });
    txt(s, a, 6.15, y, 6.5, 0.36, { fontSize: 18, bold: true }); txt(s, b, 6.15, y + 0.37, 6.5, 0.45); });
} });
