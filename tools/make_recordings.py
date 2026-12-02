#!/usr/bin/env python3
"""Record real flights from a running `touchdown serve` and embed them in web/index.html
so the dashboard replays them offline (GitHub Pages, a phone, a judge's laptop).

  python tools/make_recordings.py --url http://localhost:8080 --source qnx
Several --url values run in parallel (one server each). --source is a label shown on the page:
  qnx  = recorded inside the QNX 8.0 VM,  host = recorded from the Linux stand-in build.
"""
import argparse, json, re, sys, urllib.request, concurrent.futures as cf, pathlib, itertools

FAULTS = ["none","kill","segv","hang","leak","hog","bug","corrupt","double"]
MODES = ["qnx","naive"]
ap = argparse.ArgumentParser()
ap.add_argument("--url", action="append", required=True)
ap.add_argument("--source", default="qnx", choices=["qnx","host"])
ap.add_argument("--at", type=float, default=8.0)
ap.add_argument("--html", default=str(pathlib.Path(__file__).resolve().parent.parent/"web"/"index.html"))
a = ap.parse_args()

jobs = [(m,f) for f in FAULTS for m in MODES]
def one(i):
    m,f = jobs[i]; base = a.url[i % len(a.url)].rstrip("/")
    # a server runs one flight at a time: serialise per url with a lock
    with locks[base]:
        d = json.load(urllib.request.urlopen(f"{base}/run?mode={m}&fault={f}&at={a.at}", timeout=300))
    s = d["samples"][::2] + [d["samples"][-1]]
    d["samples"] = [[round(v,3) if k==0 else round(v,2) if k<5 else round(v,4) if k<8 else int(v) for k,v in enumerate(r)] for r in s]
    print("recorded", m, f, d["result"], flush=True)
    return f"{m}|{f}", d
import threading
locks = {u.rstrip("/"): threading.Lock() for u in a.url}
with cf.ThreadPoolExecutor(len(a.url)) as ex:
    recs = dict(ex.map(one, range(len(jobs))))
out = {"source": a.source, "recs": recs}
blob = json.dumps(out, separators=(",",":"))
p = pathlib.Path(a.html); h = p.read_text(encoding="utf-8")
h2 = re.sub(r"/\*REC_BEGIN\*/.*?/\*REC_END\*/", lambda _: "/*REC_BEGIN*/window.REC="+blob+";/*REC_END*/", h, flags=re.S)
if h2 == h and "REC_BEGIN" not in h: sys.exit("markers not found in "+str(p))
p.write_text(h2, encoding="utf-8")
print("embedded", len(blob)//1024, "KB into", p)
