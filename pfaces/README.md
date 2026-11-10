# pFaces gb_fp kernel

Unchanged copy of the `gb_fp` kernel of pFaces-SymControl (M. Khaled, M. Zamani; MIT license,
https://github.com/mkhaled87/pFaces-SymControl), taken from rob8501_safe_teleop/pfaces/gb_fp (this group).
The pFaces runtime itself (`~/pFaces-1.4-Ubuntu22.04/bin/pfaces`, or `$PFACES`) is installed separately under its
own license; without it the synthesis uses the numpy implementation of the same fixed points
(`nova2scots/synthesis.py`, `nova2scots/reach.py`).

Use the `gb_fp.cmem` variant only: `.gpu` / `.gmem` are unsound for safety (rob8501 docs, change test counts
additions only).
