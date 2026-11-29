#!/usr/bin/env python3
"""Summarise a QNX tracelogger trace (text from `traceprinter -f x.kev > x.txt`):
find the first SIGKILL and print the kernel's record of the kill and the recovery.
Usage: python tools/trace_summary.py trace/td.txt"""
import re, sys
lines = open(sys.argv[1], errors="replace").read().split("\n")
hdr = re.compile(r"^t:0x([0-9a-f]+) CPU:\d+ (\w+)\s*:(\w+)\s*(.*)$")
ev, off, prev = [], 0, 0
for i, l in enumerate(lines):
    m = hdr.match(l)
    if not m: continue
    t = int(m.group(1), 16)
    if t + off < prev - (1 << 31): off += 1 << 32      # 32-bit cycle counter wrapped
    T = t + off; prev = max(prev, T)
    ev.append((T, i, m.group(3), m.group(4).strip()))
def body(i, n=4):
    return " ".join(x.strip() for x in lines[i + 1:i + 1 + n] if x.strip() and not x.startswith("t:"))
kill = next((e for e in ev if e[2] == "SIGNAL" and "si_signo:9" in lines[e[1] + 1]), None)
if not kill: sys.exit("no SIGKILL found in trace")
sender = int(re.search(r"__pad\[0\]:0x([0-9a-f]+)", body(kill[1], 8)).group(1), 16)
print("Cycle counter is ~1 GHz, so 1 cycle = 1 ns.  Times are relative to the SIGKILL.\n")
print("  +0.000 ms  SIGNAL 9 sent (sender pid %d)" % sender)
for e in ev:
    d = (e[0] - kill[0]) / 1e6
    if 0 < d <= 12 and e[2] in ("THDEAD", "PROCDESTROY", "PROCCREATE", "PROCCREATE_NAME"):
        print("  %+8.3f ms  %-16s %s" % (d, e[2], (e[3] + " " + body(e[1])).strip()))
