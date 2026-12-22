// Builds Xasis 35\MANGAS\UPRIGHT_SIMULATIONS.pptx from the solver results (TO\run) and the pictures of
// render_upright.py. Every number on a slide is read from the result files.
// First: render_upright.py. Needs pptxgenjs (npm install pptxgenjs) and NODE_PATH pointing at its node_modules.
// Usage: node build_upright_deck.js <folder with pptxgenjs installed> <pptx skill's apply_theme.js>
const path = require("path"), fs = require("fs");
const pptxgen = require(path.join(process.argv[2], "node_modules", "pptxgenjs"));
const { applyTheme } = require(process.argv[3]);
const X35 = path.join(__dirname, ".."), RUN = path.join(X35, "TO", "run"), IMG = path.join(RUN, "img", "t");
const J = p => JSON.parse(fs.readFileSync(p, "utf8"));
const setup = J(path.join(X35, "TO", "to_setup.json"));
const R = Object.fromEntries(["FL", "RL"].map(c => [c, J(path.join(RUN, "fine_1.7", `PART_${c}`, "result.json"))]));   // the finest mesh
const EX = { FL: J(path.join(RUN, "EXTRA_FL", "result.json")), RL: J(path.join(RUN, "EXTRA_RL", "result.json")) };
const MESH = [J(path.join(RUN, "fine_3", "PART_FL", "result.json")), J(path.join(RUN, "PART_FL", "result.json")), R.FL], RL22 = J(path.join(RUN, "PART_RL", "result.json"));
const FAT = { FL: J(path.join(RUN, "fatigue_FL.json")), RL: J(path.join(RUN, "fatigue_RL.json")) }, BOLT = J(path.join(RUN, "fasteners.json"));
const EAR = J(path.join(RUN, "ear.json"));                        // 3.0, 2.2, 1.7 mm
const T = require("./upright_deck_text.js")({ R, EX, MESH, RL22, EAR, FAT, BOLT, setup });

const THEME = { name: "PUCPR Racing", headFontFace: "Calibri", bodyFontFace: "Calibri", colors: {
  dk1: "14171A", lt1: "FFFFFF", dk2: "4A535C", lt2: "EFF2F4", accent1: "CF4A1E", accent2: "2F62B5",
  accent3: "3E9C80", accent4: "F1932F", accent5: "8A949E", accent6: "E8129C", hlink: "2F62B5", folHlink: "4A535C" } };
const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE"; pres.title = "Xasis 35 welded uprights: simulation results"; pres.author = "PUCPR Racing";
pres.theme = { headFontFace: "Calibri", bodyFontFace: "Calibri" };
const C = pres.SchemeColor;
const size = f => { const b = fs.readFileSync(f); return [b.readUInt32BE(16), b.readUInt32BE(20)]; };

const title = { name: "title", type: "title", x: 0.6, y: 0.35, w: 12.1, h: 0.85, fontSize: 32, bold: true, color: C.text1, align: "left", valign: "middle", margin: 0 };
pres.defineSlideMaster({ title: "COVER", background: { color: "14171A" }, objects: [
  { placeholder: { options: { name: "title", type: "title", x: 0.7, y: 2.35, w: 5.6, h: 1.7, fontSize: 44, bold: true, color: C.background1, align: "left", valign: "top", margin: 0 }, text: "" } },
  { placeholder: { options: { name: "body", type: "body", x: 0.7, y: 4.2, w: 5.2, h: 1.6, fontSize: 18, color: C.background2, align: "left", valign: "top", margin: 0 }, text: "" } },
] });
pres.defineSlideMaster({ title: "CONTENT", background: { color: "FFFFFF" }, objects: [
  { placeholder: { options: title, text: "" } },
  { image: { path: path.join(RUN, "img", "logo.png"), x: 0.6, y: 6.92, w: 0.321, h: 0.4, altText: "PUCPR Racing shield" } },
  { text: { text: "Xasis 35 uprights, linear simulation in OptiStruct", options: { x: 1.05, y: 6.97, w: 6, h: 0.3, fontSize: 11, color: C.text2, margin: 0 } } },
], slideNumber: { x: 12.1, y: 6.97, w: 0.6, h: 0.3, fontSize: 11, color: C.text2, align: "right" } });

const add = (sec, t, notes) => { const s = pres.addSlide({ masterName: "CONTENT", sectionTitle: sec }); s.addText(t, { placeholder: "title" }); if (notes) s.addNotes(notes); return s; };
const pic = (s, f, x, y, w, h, alt, al = "c") => {                 // fit inside the box, keep proportions
  const p = path.join(IMG, f + ".png"), [a, b] = size(p), k = Math.min(w / a, h / b), W = a * k, H = b * k;
  s.addImage({ path: p, x: al === "l" ? x : x + (w - W) / 2, y: y + (h - H) / 2, w: W, h: H, altText: alt, objectName: alt.slice(0, 60) }); };
const txt = (s, t, x, y, w, h, o = {}) => s.addText(t, { x, y, w, h, isTextBox: true, margin: 0, fontSize: 16, color: C.text1, align: "left", valign: "top", ...o });
const stat = (s, big, small, x, y, w, col = C.text1) => { txt(s, big, x, y, w, 0.75, { fontSize: 40, bold: true, color: col, valign: "bottom" }); txt(s, small, x, y + 0.8, w, 0.6, { fontSize: 14, color: C.text2 }); };
const list = (s, items, x, y, w, h, o = {}) => txt(s, items.map((t, i) => ({ text: t, options: { bullet: { indent: 14 }, breakLine: i < items.length - 1, paraSpaceAfter: 9 } })), x, y, w, h, { ...o });
const bar = (s, x, y, kind = "stress", labels = ["0", "105 MPa", "210"]) => {
  const st = kind === "stress", w = st ? 3.0 : 2.8;
  s.addImage({ path: path.join(RUN, "img", `bar_${kind}.png`), x, y, w, h: 0.16, altText: `Colour scale, ${labels[0]} to ${labels[2]}${kind === "stress" ? " MPa" : ""}` });
  txt(s, labels[0], x, y + 0.19, 0.8, 0.22, { fontSize: 11, color: C.text2 });
  txt(s, labels[1], x + 0.95, y + 0.19, 0.9, 0.22, { fontSize: 11, color: C.text2, align: "center" });
  txt(s, labels[2], x + 1.75, y + 0.19, 1.0, 0.22, { fontSize: 11, color: C.text2, align: "right" });
  if (st) txt(s, "over", x + 2.79, y + 0.19, 0.5, 0.22, { fontSize: 11, color: C.text2 }); };
const card = (s, x, y, w, h) => s.addShape(pres.ShapeType.rect, { x, y, w, h, fill: { color: C.background2 }, line: { type: "none" }, objectName: "Card" });
const cap = (s, t, x, y, w, o = {}) => txt(s, t, x, y, w, 0.3, { fontSize: 12, color: C.text2, ...o });
const axis = { catAxisLabelFontFace: "+mn-lt", valAxisLabelFontFace: "+mn-lt", catAxisLabelColor: C.text2, valAxisLabelColor: C.text2, catAxisLabelFontSize: 12, valAxisLabelFontSize: 12,
  valGridLine: { color: "D9DEE2", size: 0.5 }, catGridLine: { style: "none" }, dataLabelFontFace: "+mn-lt", dataLabelFontSize: 12, dataLabelColor: C.text1, legendFontFace: "+mn-lt", legendFontSize: 12, legendColor: C.text2 };

T.build({ pres, C, add, pic, txt, stat, list, bar, card, cap, axis });
(async () => {
  const out = path.join(X35, "MANGAS", "UPRIGHT_SIMULATIONS.pptx");
  await pres.writeFile({ fileName: out });
  await applyTheme(out, THEME);
  console.log("saved", out);
})();
