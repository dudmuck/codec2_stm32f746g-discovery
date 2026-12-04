import re, sys, collections
c = collections.Counter()
for f in sys.argv[1:]:
    t = open(f, 'rb').read().decode('latin1')
    for rep in t.split('WARNING: ThreadSanitizer: ')[1:]:
        rep = rep.split('SUMMARY:')[0]
        kind = rep.split('\n')[0].split(' (pid')[0]
        tops = re.findall(r'(?:Write|Read|Previous write|Previous read|Atomic \w+|Previous atomic \w+) of size \d+.*?\n\s+#0 (\S+) (\S+)', rep)
        loc = re.search(r"Location is global '(\w+)'", rep)
        def short(x):
            return x[0] + ' ' + x[1].split('/')[-1]
        key = (kind, loc.group(1) if loc else '?', ' <-> '.join(sorted(short(x) for x in tops[:2])))
        c[key] += 1
for (kind, loc, pair), n in sorted(c.items(), key=lambda kv: (kv[0][1], kv[0][2])):
    print('%2d  %-10s %-22s %s' % (n, kind, loc, pair))
