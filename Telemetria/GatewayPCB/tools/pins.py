import sys
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from sexp import parse, find, first
lib, name = sys.argv[1], sys.argv[2]
root = parse(open(lib, encoding="utf-8").read())
syms = {s[1]: s for s in find(root, "symbol")}
s = syms[name]
ext = first(s, "extends")
if ext:
    print("extends", ext[1]); s = syms[ext[1]]
for sub in find(s, "symbol"):
    for p in find(sub, "pin"):
        at = first(p, "at")
        print(sub[1], p[1], p[2], at[1:], first(p, "name")[1], first(p, "number")[1], "hide" if any(e == "hide" for e in p) or first(p,"hide") else "")
for pr in find(s, "property"):
    print("PROP", pr[1], "=", pr[2])
