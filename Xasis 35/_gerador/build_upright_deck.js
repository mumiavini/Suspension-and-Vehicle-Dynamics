// Builds Xasis 35\MANGAS\UPRIGHT_SIMULATIONS.pptx from the solver results (TO\run) and the pictures of
// render_upright.py. Every number on a slide is read from the result files.
// First: render_upright.py. Needs pptxgenjs (npm install pptxgenjs) and NODE_PATH pointing at its node_modules.
// Usage: node build_upright_deck.js <folder with pptxgenjs installed> <pptx skill's apply_theme.js>
const path = require("path"), fs = require("fs");
const X35 = path.join(__dirname, ".."), RUN = path.join(X35, "TO", "run"), IMG = path.join(RUN, "img", "t");
const J = p => JSON.parse(fs.readFileSync(p, "utf8"));
const setup = J(path.join(X35, "TO", "to_setup.json"));
const R = Object.fromEntries(["FL", "RL"].map(c => [c, J(path.join(RUN, "fine_1.7", `PART_${c}`, "result.json"))]));   // the finest mesh
const EX = { FL: J(path.join(RUN, "EXTRA_FL", "result.json")), RL: J(path.join(RUN, "EXTRA_RL", "result.json")) };
const MESH = [J(path.join(RUN, "fine_3", "PART_FL", "result.json")), J(path.join(RUN, "PART_FL", "result.json")), R.FL], RL22 = J(path.join(RUN, "PART_RL", "result.json"));
const FAT = { FL: J(path.join(RUN, "fatigue_FL.json")), RL: J(path.join(RUN, "fatigue_RL.json")) }, BOLT = J(path.join(RUN, "fasteners.json"));
const EAR = J(path.join(RUN, "ear.json"));                        // 3.0, 2.2, 1.7 mm
const STATS = J(path.join(RUN, "mesh_stats.json"));
const T = require("./upright_deck_text.js")({ R, EX, MESH, RL22, EAR, FAT, BOLT, setup, STATS });

const D = require("./deck_base.js")({ pp: process.argv[2], theme: process.argv[3], title0: "Xasis 35 welded uprights: simulation report",
  footer: "Xasis 35 uprights, linear simulation in OptiStruct", IMG, BARS: path.join(RUN, "img") });
T.build(D);
D.save(path.join(X35, "MANGAS", "UPRIGHT_SIMULATIONS.pptx"));
