import sys, hashlib, importlib, numpy as np
root, log = sys.argv[1], sys.argv[2]
sys.path.insert(0, root)
from line_follower.perception.log import load
from line_follower.line_map import LineMap
_, d = load(log)
m = LineMap(map_near_priority=True, map_near_margin=0, map_far_confirm=3, map_hill_elev=True)
for i in np.nonzero(d['used'])[0]:
    far = d['far'][i] if 'far' in d else None
    m.update((d['line'][i]*255).astype(np.uint8), (d['valid'][i]*255).astype(np.uint8), tuple(float(v) for v in d['pose'][i]), slope=int(d['slope'][i]), elev=float(d['elev'][i]))
h = hashlib.sha256()
for name in ('grid','seen','conf','near','pend','miss','hill_line'):
    a = getattr(m, name, None)
    if a is not None: h.update(name.encode()); h.update(np.ascontiguousarray(a).tobytes())
print(int(np.count_nonzero(d['used'])), h.hexdigest())
