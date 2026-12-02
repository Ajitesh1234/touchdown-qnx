#!/usr/bin/env python3
"""Record real flights from a running `touchdown serve` and embed them in web/index.html
so the dashboard replays them offline (GitHub Pages, a phone, a judge's laptop).

  python tools/make_recordings.py --url http://localhost:8080 --source qnx                       (booster: serve /tmp/touchdown)
  python tools/make_recordings.py --url http://localhost:8080 --source qnx --plant instrument   (instrument: serve /tmp/touchdown_inst)
Several --url values run in parallel (one server each). --source is a label shown on the page:
  qnx  = recorded inside the QNX 8.0 VM,  host = recorded from the Linux stand-in build.
"""
import argparse, json, re, sys, urllib.request, concurrent.futures as cf, pathlib, itertools

PLANTS = {  # per plant: faults to record, default fault time, page markers, JS variable
    "booster":    {"faults": ["none","kill","segv","hang","leak","hog","bug","corrupt","double"], "at": 8.0, "mark": "REC",  "var": "REC"},
    "instrument": {"faults": ["none","kill","hang","bug","corrupt","double"],                      "at": 5.0, "mark": "RECI", "var": "REC_I"},
}
MODES = ["qnx","naive"]
ap = argparse.ArgumentParser()
ap.add_argument("--url", action="append", required=True)
ap.add_argument("--source", default="qnx", choices=["qnx","host"])
ap.add_argument("--plant", default="booster", choices=list(PLANTS))
ap.add_argument("--at", type=float, default=None, help="fault time in simulated seconds (default depends on the plant)")
ap.add_argument("--html", default=str(pathlib.Path(__file__).resolve().parent.parent/"web"/"index.html"))
a = ap.parse_args()
P = PLANTS[a.plant]; FAULTS = P["faults"]
if a.at is None: a.at = P["at"]

jobs = [(m,f) for f in FAULTS for m in MODES]
def one(i):
    m,f = jobs[i]; base = a.url[i % len(a.url)].rstrip("/")
    # a server runs one flight at a time: serialise per url with a lock
    with locks[base]:
        d = json.load(urllib.request.urlopen(f"{base}/run?mode={m}&fault={f}&at={a.at}", timeout=300))
    s = d["samples"][::2] + [d["samples"][-1]]
    if a.plant == "booster":
        d["samples"] = [[round(v,3) if k==0 else round(v,2) if k<5 else round(v,4) if k<8 else int(v) for k,v in enumerate(r)] for r in s]
    else:   # instrument rows: t, tip, surface, speed, force, penetration, cmd, safe state, peak force, who is in command
        d["samples"] = [[round(v,3) if k<9 else int(v) for k,v in enumerate(r)] for r in s]
    print("recorded", m, f, d["result"], flush=True)
    return f"{m}|{f}", d
import threading
locks = {u.rstrip("/"): threading.Lock() for u in a.url}
with cf.ThreadPoolExecutor(len(a.url)) as ex:
    recs = dict(ex.map(one, range(len(jobs))))
out = {"source": a.source, "recs": recs}
blob = json.dumps(out, separators=(",",":"))
p = pathlib.Path(a.html); h = p.read_text(encoding="utf-8")
mk = P["mark"]
if mk+"_BEGIN" not in h: sys.exit("markers /*%s_BEGIN*/ ... /*%s_END*/ not found in %s" % (mk, mk, p))
h2 = re.sub(r"/\*%s_BEGIN\*/.*?/\*%s_END\*/" % (mk, mk), lambda _: "/*%s_BEGIN*/window.%s=%s;/*%s_END*/" % (mk, P["var"], blob, mk), h, flags=re.S)
p.write_text(h2, encoding="utf-8")
print("embedded", len(blob)//1024, "KB into", p)
