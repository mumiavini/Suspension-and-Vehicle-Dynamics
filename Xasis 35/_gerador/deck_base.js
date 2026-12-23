// What the simulation decks share: theme, layouts and slide helpers (build_upright_deck.js, build_rocker_deck.js).
const path = require("path"), fs = require("fs");
module.exports = ({ pp, theme, title0, footer, IMG, BARS }) => {
const pptxgen = require(path.join(pp, "node_modules", "pptxgenjs"));
const { applyTheme } = require(theme);
const THEME = { name: "PUCPR Racing", headFontFace: "Calibri", bodyFontFace: "Calibri", colors: {
  dk1: "14171A", lt1: "FFFFFF", dk2: "4A535C", lt2: "EFF2F4", accent1: "CF4A1E", accent2: "2F62B5",
  accent3: "3E9C80", accent4: "F1932F", accent5: "8A949E", accent6: "E8129C", hlink: "2F62B5", folHlink: "4A535C" } };
const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE"; pres.title = title0; pres.author = "PUCPR Racing";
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
  { image: { path: path.join(BARS, "logo.png"), x: 0.6, y: 6.92, w: 0.321, h: 0.4, altText: "PUCPR Racing shield" } },
  { text: { text: footer, options: { x: 1.05, y: 6.97, w: 6, h: 0.3, fontSize: 11, color: C.text2, margin: 0 } } },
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
  s.addImage({ path: path.join(BARS, `bar_${kind}.png`), x, y, w, h: 0.16, altText: `Colour scale, ${labels[0]} to ${labels[2]}${kind === "stress" ? " MPa" : ""}` });
  txt(s, labels[0], x, y + 0.19, 0.8, 0.22, { fontSize: 11, color: C.text2 });
  txt(s, labels[1], x + 0.95, y + 0.19, 0.9, 0.22, { fontSize: 11, color: C.text2, align: "center" });
  txt(s, labels[2], x + 1.75, y + 0.19, 1.0, 0.22, { fontSize: 11, color: C.text2, align: "right" });
  if (st) txt(s, "over", x + 2.79, y + 0.19, 0.5, 0.22, { fontSize: 11, color: C.text2 }); };
const card = (s, x, y, w, h) => s.addShape(pres.ShapeType.rect, { x, y, w, h, fill: { color: C.background2 }, line: { type: "none" }, objectName: "Card" });
const cap = (s, t, x, y, w, o = {}) => txt(s, t, x, y, w, 0.3, { fontSize: 12, color: C.text2, ...o });
const axis = { catAxisLabelFontFace: "+mn-lt", valAxisLabelFontFace: "+mn-lt", catAxisLabelColor: C.text2, valAxisLabelColor: C.text2, catAxisLabelFontSize: 12, valAxisLabelFontSize: 12,
  valGridLine: { color: "D9DEE2", size: 0.5 }, catGridLine: { style: "none" }, dataLabelFontFace: "+mn-lt", dataLabelFontSize: 12, dataLabelColor: C.text1, legendFontFace: "+mn-lt", legendFontSize: 12, legendColor: C.text2 };

const hd = (t, i) => ({ text: t, options: { bold: true, color: C.background1, fill: { color: C.text1 }, align: i ? "right" : "left" } });
// a table: header row, rows, first column on the left; o.left: every column on the left
const table = (s, head, rows, name, o) => { const { left, size: fs = 14, rowH = 0.38, headH = rowH, ...rest } = o, al = i => (i && !left ? "right" : "left");
  s.addTable([head.map((t, i) => ({ ...hd(t, i), options: { ...hd(t, i).options, align: al(i) } })), ...rows.map((r, k) => r.map((t, i) => ({ text: String(t), options: { align: al(i), bold: left && !i, fill: { color: k % 2 ? C.background2 : C.background1 } } })))],
    { fontSize: fs, color: C.text1, rowH: [headH, ...rows.map(() => rowH)], valign: "middle", margin: [0.03, 0.08, 0.03, 0.08], border: { type: "none" }, objectName: name, ...rest }); };
const code = (s, lines, x, y, w, h, fs = 12) => { s.addShape(pres.ShapeType.rect, { x, y, w, h, fill: { color: C.background2 }, line: { type: "none" }, objectName: "Code" });
  txt(s, lines.map((t, i) => ({ text: t, options: { breakLine: i < lines.length - 1 } })), x + 0.15, y + 0.1, w - 0.3, h - 0.2, { fontFace: "Courier New", fontSize: fs }); };
const save = async out => { await pres.writeFile({ fileName: out }); await applyTheme(out, THEME); console.log("saved", out); };
// the scripts to run, the HyperMesh commands they contain and the two programs they call
const commands = (s, runs, deck, nt) => { const h = 0.2 * runs.length + 0.25; let y = 1.35; code(s, runs, 0.6, y, 12.1, h, 13); y += h + 0.12;
  const head = t => { txt(s, t, 0.6, y, 12.1, 0.32, { fontSize: 16, bold: true }); y += 0.36; };
  head("HyperMesh commands inside the scripts (mesh.tcl, 1.7 mm run)");
  code(s, ['*geomimport "auto_detect" "part.step" "CleanupTol=-0.01" "TargetUnits=Scale: 1.0"', "*createmark solids 1 all", '*createstringarray 3 "pars: post_cln fix_comp_bdr" "tet: 99 1.3 2 0 0.8" "2d: 1 0 1 1.7 0.34 25 1"', "*tetmesh solids 1 1 elements 0 -1 1 3"], 0.6, y, 12.1, 1.05, 13); y += 1.17;
  head("Programs the scripts call, from C:\\Program Files\\Altair\\2026.1");
  code(s, ["hwdesktop\\hw\\bin\\win64\\hmbatch.exe -tcl mesh.tcl", `hwsolvers\\scripts\\optistruct.bat ${deck} -nt ${nt}`], 0.6, y, 12.1, 0.65, 13); y += 0.75;
  txt(s, NOTE, 0.6, y, 12.1, 0.6, { fontSize: 14, color: C.text2 }); };
const NOTE = "In the \"2d:\" text, 1.7 is the element size and 0.34 the smallest size allowed (one fifth). The other numbers are quoted exactly as used; look them up under *tetmesh in Altair's HyperMesh reference before changing them.";
return { pres, C, add, pic, txt, stat, list, bar, card, cap, axis, table, code, commands, save };
};
