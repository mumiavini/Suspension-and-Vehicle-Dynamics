// The slides of build_upright_deck.js.
module.exports = ({ R, EX, MESH, RL22, EAR, FAT, BOLT, setup }) => ({ build: ({ pres, C, add, pic, txt, stat, list, bar, card, cap, axis }) => {
  const K = ["static_1g", "bump_3g", "braking_1.5g", "acceleration", "cornering_1.5g_outer", "cornering_1.5g_inner", "brake1g_corner1g_outer", "accel0.8g_corner1g_outer"];
  const NAME = { "static_1g": "Standing still", "bump_3g": "3 g bump", "braking_1.5g": "Braking 1.5 g", "acceleration": "Acceleration 1.09 g", "cornering_1.5g_outer": "Cornering 1.5 g, outer",
    "cornering_1.5g_inner": "Cornering 1.5 g, inner", "brake1g_corner1g_outer": "Brake 1 g + corner 1 g", "accel0.8g_corner1g_outer": "Accel 0.8 g + corner 1 g" };
  const FILE = { "static_1g": "static_1g", "bump_3g": "bump_3g", "braking_1.5g": "braking_1", "acceleration": "acceleration", "cornering_1.5g_outer": "cornering_1", "cornering_1.5g_inner": "cornering_1_inner",
    "brake1g_corner1g_outer": "brake1g_corner1g_outer_corner", "accel0.8g_corner1g_outer": "accel0_corner" };
  Object.keys(NAME).forEach(k => { NAME[k] = NAME[k].replace(/ g\b/g, "\u00a0g").replace(/corner (?=1)/, "corner\u00a0"); });
  const vm = (c, k) => { const x = R[c].cases[k].vm_max_away, r = Math.round(x); return x % 1 === 0.5 && r % 2 ? r - 1 : r; }, SF = setup.safety_factor, LIM = setup.stress_limit_MPa;
  const cam = c => (Math.abs(R[c].cases["cornering_1.5g_outer"].camber_deg) / SF).toFixed(3) + "°";
  const worst = c => Math.max(...K.map(k => vm(c, k)));
  const kc = v => `${Math.floor(v / 1000)},000`;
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
  s = add("Summary", "Both uprights pass with the loads multiplied by 1.5",
    "Stress is von Mises at the surface with the loads multiplied by 1.5, leaving out 3 mm round the bolt holes and the bearing seat. Camber is at the real 1.5 g cornering load. The limits are the yield strength of AISI 1020 and the 0.10 degree target.");
  [["FL", "Front", 0.6], ["RL", "Rear", 6.8]].forEach(([c, n, x]) => {
    card(s, x, 1.45, 5.9, 3.85);
    pic(s, c === "FL" ? "FL_brake1g_corner1g_outer_corner" : "RL_corner_iso", x + 0.2, 1.6, 1.9, 3.55, `${n} upright in its worst load case`);
    txt(s, `${n}, ${R[c].mass_kg.toFixed(2)} kg`, x + 2.35, 1.6, 3.4, 0.4, { fontSize: 20, bold: true });
    const v = worst(c);
    stat(s, `${v} MPa`, `highest stress, limit ${LIM.toFixed(0)} MPa`, x + 2.35, 2.0, 3.4, v > LIM ? C.accent1 : C.text1);
    stat(s, cam(c), `camber change, limit ${setup.camber_max_deg.toFixed(2)}°`, x + 2.35, 3.5, 3.4);
  });
  txt(s, [{ text: "This holds if ", options: { bold: true } }, { text: "the welds go right through the plate and their roots are inspected. " }, { text: "Not covered: ", options: { bold: true } }, { text: "kerb strikes, crash loads and the sizes of the bought parts, which are still estimates." }], 0.6, 5.6, 12.1, 0.9, { fontSize: 18 });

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
  s = add("Front", "Front braking: the caliper plate now has margin", "Whole part on the left, the caliper plate enlarged on the right. The bolt load enters the model through a few nodes at each hole, so the magenta ring is not a reliable value.");
  pic(s, "FL_brake_iso_out", 0.6, 1.4, 2.9, 5.0, "Front upright in braking");
  pic(s, "FL_brake_close_iso_out", 3.7, 1.4, 5.0, 5.0, "Caliper plate in braking, enlarged");
  stat(s, `${vm("FL", "braking_1.5g")} MPa`, "where the plate's long edges run into the housing; the first design had 208", 9.1, 1.35, 3.6);
  list(s, ["Each caliper bolt pulls with up to 4.4 kN, 6.6 kN with the 1.5 factor", `${Math.round(R.FL.cases["braking_1.5g"].vm_max)} MPa shows at the bolt holes (magenta). The load enters the model there, so the M6 threads are checked by hand`, "The rest of the part is lightly loaded"], 9.1, 3.05, 3.6, 3.2);
  bar(s, 9.1, 6.2);

  s = add("Front", `Two front details redrawn: peak ${EAR.ear_before} MPa down to ${worst("FL")}`, "Both designs on the same 1.7 mm mesh, loads times 1.5. Tie-rod arm: 1 g braking plus 1 g cornering. Caliper plate: 1.5 g braking. The chart is the new design on three meshes; a peak in a perfectly sharp inside corner keeps rising as the mesh gets finer, so the welds there are judged in fatigue.");
  [["FL_ear", "Tie-rod arm", 0.6, 1.3], ["FL_lug", "Caliper plate", 0.6, 4.05]].forEach(([f, n, x, y]) => ["before", "after"].forEach((t, i) => {
    pic(s, `${f}_${t}`, x + i * 3.1, y, 2.9, 2.3, `${n}, ${t}`);
    const v = f === "FL_ear" ? (i ? EAR.mesh[2].ear : EAR.ear_before) : (i ? vm("FL", "braking_1.5g") : 208);
    cap(s, `${n} ${t}: ${v} MPa`, x + i * 3.1, y + 2.32, 2.9, { align: "center" }); }));
  const cat = MESH.map(p => `${p.size_mm.toFixed(1)} mm`);
  s.addChart(pres.charts.LINE, [
    { name: "Lower plate at the housing", labels: cat, values: EAR.mesh.map(e => e.housing) },
    { name: "Tie-rod arm corner", labels: cat, values: EAR.mesh.map(e => e.ear) },
    { name: "Caliper plate, braking", labels: cat, values: MESH.map(p => Math.round(p.cases["braking_1.5g"].vm_max_away)) },
    { name: "Limit", labels: cat, values: MESH.map(() => LIM) }],
    { ...axis, x: 7.0, y: 1.3, w: 5.8, h: 3.6, chartColors: [C.accent1, C.accent4, C.accent2, C.accent5], lineSize: 2.5, lineDataSymbolSize: 8, valAxisMinVal: 50, valAxisMaxVal: 250, valAxisMajorUnit: 50, showLegend: true, legendPos: "b",
      showTitle: true, title: "New design: stress (MPa) against element size", titleFontFace: "+mn-lt", titleFontSize: 14, titleColor: C.text1, altText: "Stress against element size" });
  list(s, ["The tie-rod ears now flare from 20 to 28 mm into the side plate", "The caliper plate's long edges now run on as near tangents to the housing", `The worst point is now where the lower plate meets the housing: ${EAR.mesh.map(e => e.housing).join(", ")} MPa on 3.0, 2.2 and 1.7 mm meshes. It is a sharp corner, so it keeps rising; read clear of the corner, no weld exceeds ${Math.round(FAT.FL.static_weld_stress.MPa)} MPa`], 7.1, 5.0, 5.6, 1.75, { fontSize: 14 });

  s = add("Front", "Front cornering: the upper arm bends, camber moves " + cam("FL"), "Left: stress with loads times 1.5. Right: displacement of the same case, drawn 150 times larger than real. The red lines are the shape at rest.");
  pic(s, "FL_corner_iso", 0.6, 1.4, 3.3, 4.8, "Front upright in cornering, stress"); bar(s, 0.75, 6.3);
  pic(s, "FL_corner_shape", 4.6, 1.4, 3.5, 4.8, "Front upright in cornering, deflection drawn 150 times larger"); bar(s, 5.0, 6.3, "viridis", ["0", "deflection", "0.125 mm"]);
  stat(s, `${vm("FL", "cornering_1.5g_outer")} MPa`, "where the lower plate meets the housing (side-plate bends: " + Math.round(R.FL.cases["cornering_1.5g_outer"].spots[2][0]) + " MPa)", 9.1, 1.35, 3.6);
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

  // ---- welds and fasteners
  pres.addSection({ title: "Welds and bolts" });
  s = add("Welds and bolts", "The welds last, but only if their roots are inspected", "Structural hot-spot stress method (IIW). At every weld line the stress is read 0.4 and 1.0 plate thicknesses away and extrapolated to the weld. The colour is the largest swing between any two load cases at the real loads. Fatigue class 71 for a weld from one side with full penetration and inspected root, 36 if the root is not inspected, safety factor 1.25 on stress. The classes come from secondary sources quoting the IIW 2008 recommendations: check the original. The 100,000 cycle target is our own assumption: 20 worst-case swings per km for 5000 km.");
  [["FL", "Front", 0.6], ["RL", "Rear", 4.6]].forEach(([c, n, x]) => { pic(s, `${c}_weld_iso`, x, 1.4, 3.6, 4.6, `${n}: stress swing at the welds`); cap(s, `${n}: worst swing ${Math.round(FAT[c].range_max_MPa)} MPa`, x, 6.02, 3.6, { align: "center" }); });
  bar(s, 2.9, 6.4, "stress", ["0", "swing", "154 MPa"]);
  stat(s, kc(FAT.FL.cycles["one side"]), "front: worst-case swings to failure, target 100,000", 9.1, 1.35, 3.6);
  stat(s, kc(FAT.RL.cycles["one side"]), "rear: the same", 9.1, 2.85, 3.6);
  list(s, [`Without root inspection: only ${kc(FAT.FL.cycles["root not inspected"])} front and ${kc(FAT.RL.cycles["root not inspected"])} rear`, `Static strength of the welds, loads times 1.5: ${Math.round(FAT.FL.static_weld_stress.MPa)} MPa front, ${Math.round(FAT.RL.static_weld_stress.MPa)} MPa rear, limit ${LIM.toFixed(0)}`, "The rear side plate was widened at the toe-link ears: its worst swing was 169 MPa", "The target is our assumption: 20 worst swings per km for 5000 km"], 9.1, 4.25, 3.6, 2.4, { fontSize: 14 });

  const b8 = c => BOLT[c].bolt.grades["8.8"];
  s = add("Welds and bolts", "M6 class 8.8 caliper bolts hold; stronger ones do not help", "Hand calculation with EN 1993-1-8 resistances, loads times 1.5, thread in the shear plane. Fully tightening a 10.9 or 12.9 bolt would pull harder than the thread in the 1020 plate can take. Bolt fatigue is not checked. The bearing is held outboard by a retaining compound at 6.5 MPa, the least shear strength in the data sheet, at room temperature.");
  pic(s, "FL_brake_close_iso_rear", 0.6, 1.4, 4.4, 4.9, "Front caliper plate, seen from the rear");
  const th = (t, i) => ({ text: t, options: { bold: true, color: C.background1, fill: { color: C.text1 }, align: i ? "right" : "left" } }), pc = v => `${Math.round(v * 100)}%`;
  s.addTable([["Check", "Front", "Rear"].map(th), ...[
    ["Worst bolt shear, real load", ...["FL", "RL"].map(c => `${f1(BOLT[c].bolt.shear_N / 1000)} kN`)],
    ["Class 8.8 bolt, share of strength used", ...["FL", "RL"].map(c => pc(b8(c).use))],
    ["Plate thread, fully tightened 8.8", ...["FL", "RL"].map(c => pc(b8(c).thread_use_at_full_preload))],
    ["Plate thread, fully tightened 10.9", ...["FL", "RL"].map(c => pc(BOLT[c].bolt.grades["10.9"].thread_use_at_full_preload))],
    ["Outward push on the bearing", ...["FL", "RL"].map(c => `${f1(BOLT[c].bearing.push_outboard_N / 1000)} kN`)],
    ["Retaining compound can hold", ...["FL", "RL"].map(c => `${Math.round(BOLT[c].bearing.compound_holds_N / 1000)} kN`)]].map((q, k) => q.map((t, i) => ({ text: t, options: { align: i ? "right" : "left", fill: { color: k % 2 ? C.background2 : C.background1 } } })))],
    { x: 5.4, y: 1.5, w: 7.3, colW: [4.7, 1.3, 1.3], fontSize: 16, color: C.text1, rowH: 0.42, valign: "middle", border: { type: "none" }, objectName: "Bolt and bearing checks" });
  list(s, ["Use class 8.8: tightening a 10.9 or 12.9 fully would overload the thread in the plate", "In hard braking the joint slips and the bolts carry shear, so keep the holes close-fitting", "A shoulder stops the bearing inboard; a retaining compound such as Loctite 641 holds it outboard"], 5.4, 4.75, 7.3, 1.8);

  // ---- next
  pres.addSection({ title: "Next steps" });
  s = add("Next steps", "What is left before cutting metal");
  pic(s, "FL_weld_iso_out", 0.6, 1.4, 2.2, 5.0, "Front upright welds"); pic(s, "RL_weld_iso_out", 2.9, 1.4, 2.2, 5.0, "Rear upright welds");
  const st = [["Confirm the bought parts", "Ball joint taper, CV joint, hub nut and rod ends are still estimates, and the shape is cut to them"], ["Agree the welds with the welder", "Full penetration on 3 mm plate, roots inspected; weld a sample joint first and cut it open"],
    ["Check the wishbone ends", "Small areas stand up to 4 mm outside the space kept for the moving links"], ["Choose bolts and compound", "M6 class 8.8 for the calipers; a retaining compound rated for the hub's temperature"], ["Decide on kerb and crash loads", "Neither is in the load cases yet"]];
  st.forEach(([a, b], i) => { const y = 1.45 + i * 1.0;
    s.addText(String(i + 1), { shape: pres.ShapeType.ellipse, x: 5.4, y: y + 0.04, w: 0.5, h: 0.5, fill: { color: i ? C.text1 : C.accent1 }, color: C.background1, bold: true, fontSize: 16, align: "center", valign: "middle", margin: 0, objectName: `Step ${i + 1}` });
    txt(s, a, 6.15, y, 6.5, 0.36, { fontSize: 18, bold: true }); txt(s, b, 6.15, y + 0.37, 6.5, 0.45); });
} });
