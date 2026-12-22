r"""
Further simulations of the fabricated uprights, on top of ``check_upright.py``'s nine static cases.

``--fine SIZE``  the same nine static cases again on a finer mesh, in ``TO\run\fine_<SIZE>\PART_<cid>``,
                 to see whether the stress peaks have settled.
``--extra``      linear buckling of the four most stressed cases (loads x 1.5) and the first natural frequencies of the
                 bare upright held at its joints (no wheel, hub or brake mass on it), in
                 ``TO\run\EXTRA_<cid>``.
``--gather``     the displacement fields of the static run, for the pictures (with ``--fine``: of that run).
``--report``     rewrite ``MANGAS\UPRIGHTS.md`` and its stress pictures from the ``--fine`` run.

Usage:  python simulate_upright.py [--fine 1.7] [--extra] [--gather] [--corners FL RL] [--nt 8]
OptiStruct runs go one at a time: two do not fit in memory.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import check_upright as K  # noqa: E402
import to_run as T  # noqa: E402

N_BUCK, N_MODES, N_CASES = 1, 6, 4
SETUP = json.load(open(os.path.join(K.TO, "to_setup.json"), encoding="utf-8"))


def fine(cid: str, size: float, nt: int):
    run = K.RUN
    K.RUN = os.path.join(run, f"fine_{size:g}")
    try:
        K.static(cid, size, nt)
    finally:
        K.RUN = run


def extra(cid: str, size: float, nt: int):
    """Buckling and natural frequencies in one deck: static subcases first, the rest refer to them."""
    rd = os.path.join(K.RUN, f"EXTRA_{cid}")
    os.makedirs(rd, exist_ok=True)
    X, el = K.mesh(cid, size, rd)
    sets, ctr = K.ties(cid, X)
    path = os.path.join(rd, f"extra_{cid}.fem")
    ids, _, names = K.deck(path, cid, X, el, sets, ctr, SETUP)
    txt = open(path, encoding="ascii").read()
    bulk = txt.split("BEGIN BULK\n", 1)[1]
    st = json.load(open(os.path.join(K.RUN, f"PART_{cid}", "result.json")))["cases"]
    worst = sorted(names[:8], key=lambda k: -st[k]["vm_max_away"])[:N_CASES]
    cases = [(i, k) for i, k in enumerate(names[:8], 1) if k in worst]          # i: its load set, 100 + i
    L = ["CEND", "SPC=1", "DISPLACEMENT(PUNCH)=ALL"]
    for i, nm in cases:
        L += [f"SUBCASE {i}", f"  LABEL={nm}", "  ANALYSIS=STATICS", f"  LOAD={100 + i}"]
    for i, nm in cases:
        L += [f"SUBCASE {20 + i}", f"  LABEL=buckling {nm}", "  ANALYSIS=BUCK", "  METHOD=901", f"  STATSUB={i}"]
    L += ["SUBCASE 40", "  LABEL=modes", "  ANALYSIS=MODES", "  METHOD=902", "BEGIN BULK",
          f"EIGRL,901,0.0,,{N_BUCK}", f"EIGRL,902,,,{N_MODES}"]
    with open(path, "w", encoding="ascii") as f:
        f.write("\n".join(L) + "\n" + bulk)
    dt = T.run_optistruct(path, nt)
    sub, val = read_punch(path[:-4] + ".pch", len(X))
    np.savez_compressed(os.path.join(rd, "result.npz"), X=X, el=el, **{f"u_{a}_{b}": u for (a, b), u in sub.items()})
    res = {"nodes": len(X), "size_mm": size, "solve_s": round(dt),
           "buckling_factor": {nm: [round(val[20 + i, m], 2) for m in range(1, N_BUCK + 1) if (20 + i, m) in val]
                               for i, nm in cases},
           "frequencies_Hz": [round(np.sqrt(abs(val[40, m])) / (2 * np.pi), 1) for m in range(1, N_MODES + 1)]}
    json.dump(res, open(os.path.join(rd, "result.json"), "w"), indent=1)
    print(cid, json.dumps(res, indent=1), flush=True)


def read_punch(path: str, n: int):
    """Displacements / mode shapes of the part's nodes: {(subcase, mode): (n, 3)}, and eigenvalues."""
    out, val = {}, {}
    sid = mode = 0
    cur = None
    with open(path) as f:
        for ln in f:
            if ln[0] == "$":
                if ln.startswith("$TITLE"):
                    cur, mode = None, 0
                elif ln.startswith("$SUBCASE ID"):
                    sid = int(ln.split("=")[1].split()[0])
                elif ln.startswith("$EIGENVALUE"):
                    m = re.match(r"\$EIGENVALUE\s*=\s*(\S+)\s+MODE\s*=\s*(\d+)", ln)
                    mode = int(m[2])
                    val[sid, mode] = float(m[1])
                continue
            if ln.startswith("-CONT-"):
                continue
            if cur is None:
                if sid <= 8:                                     # the static fields come from the main run
                    continue
                cur = out[sid, mode] = np.zeros((n, 3))
            p = ln.split()
            i = int(p[0])
            if i <= n:
                cur[i - 1] = [float(v) for v in p[2:5]]
    return out, val


def gather(cid: str):                                             # of K.RUN
    rd = os.path.join(K.RUN, f"PART_{cid}")
    z = np.load(os.path.join(rd, "result.npz"))
    n = len(z["X"])
    m = sum(1 for ln in open(os.path.join(rd, f"part_{cid}.fem")) if ln.startswith("GRID"))
    d = K.read_disp(os.path.join(rd, f"part_{cid}.disp"), m)
    np.savez_compressed(os.path.join(rd, "disp.npz"), u=d[:, :n, :3].astype(np.float32))
    print(cid, "largest displacement, mm:",
          {str(k): round(float(np.linalg.norm(d[i, :n, :3], axis=1).max()), 3) for i, k in enumerate(z["names"])}, flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fine", type=float)
    ap.add_argument("--extra", action="store_true")
    ap.add_argument("--gather", action="store_true")
    ap.add_argument("--report", action="store_true")
    ap.add_argument("--corners", nargs="+", default=["FL", "RL"])
    ap.add_argument("--size", type=float, default=3.0, help="mesh of --extra, mm")
    ap.add_argument("--nt", type=int, default=8)
    a = ap.parse_args()
    for cid in a.corners:
        if a.extra:
            extra(cid, a.size, a.nt)
        if a.fine and not (a.gather or a.report):
            fine(cid, a.fine, a.nt)
    if a.fine:
        K.RUN = os.path.join(K.RUN, f"fine_{a.fine:g}")
    for cid in a.corners:
        if a.gather:
            gather(cid)
        if a.report:
            K.stress_picture(cid)
    if a.report:
        K.report()


if __name__ == "__main__":
    main()
