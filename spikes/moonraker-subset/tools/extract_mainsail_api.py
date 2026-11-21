import re, sys, glob, collections
www = sys.argv[1]
methods = collections.Counter()
paths = collections.Counter()
for f in glob.glob(www + "/assets/*.js"):
    s = open(f, encoding="utf-8", errors="replace").read()
    for m in re.findall(r'["\'`]((?:server|printer|machine|access|connection|notify)\.[a-z_]+(?:\.[a-z_]+)*)["\'`]', s):
        methods[m] += 1
    for p in re.findall(r'["\'`](/(?:server|printer|machine|access|api)/[A-Za-z0-9_/\.\-]+)', s):
        paths[p] += 1
print("RPC methods:", len(methods))
for m in sorted(methods):
    print("  ", m)
print("HTTP paths:", len(paths))
for p in sorted(paths):
    print("  ", p)
