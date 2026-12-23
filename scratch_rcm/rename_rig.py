"""Rename 'rig' -> 'setup' in the repo's tracked text files (user 2026-12-19: "instead of rig call it setup everywhere")."""
import re, subprocess, sys
files = subprocess.run(["git", "grep", "-l", "-I", "-i", "-E", r"\brig"], capture_output=True, text=True).stdout.split()
files = [f for f in files if not f.startswith("results/")]
SPECIAL = [("NO-RIG", "NO-SPONGE-SETUP"), ("no-rig", "no-sponge-setup"), ("no_rig", "no_sponge_setup"),
           ("RIG REMOVED", "SETUP REMOVED"), ("rig_checks", "setup_checks"), ("scene_rig", "scene_setup"),
           ("rig_top", "setup_top"), ("rig_overlays", "setup_overlays")]
def case(m):
    w = m.group(0)
    base = {"rig": "setup", "rigs": "setups"}[w.lower().rstrip("'s") if w.lower().endswith("'s") else w.lower()] \
        if not w.lower().endswith("'s") else "setup"
    out = base + ("'s" if w.lower().endswith("'s") else "")
    if w.isupper():
        return out.upper()
    if w[0].isupper():
        return out[0].upper() + out[1:]
    return out
changed = {}
for f in files:
    s = open(f, encoding="utf-8").read()
    t = s
    for a, b in SPECIAL:
        t = t.replace(a, b)
    t = re.sub(r"\b[Rr][Ii][Gg](s|'s)?\b", case, t)
    if t != s:
        changed[f] = sum(1 for x, y in zip(s.splitlines(), t.splitlines()) if x != y)
        if "--apply" in sys.argv:
            open(f, "w", encoding="utf-8").write(t)
for f, n in changed.items():
    print(n, f)
