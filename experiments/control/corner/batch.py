"""Run many (config, seed) simulations in worker processes -> list of metric dicts."""
import os
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

_G = {}


def _init(name):
    from track import load
    from sim import bag_path_library
    run, gt, fs = load(name)
    _G.update(gt=gt, fs=fs, lib=bag_path_library(run, gt, fs))


def _one(job):
    from sim import Sim, SimCfg, metrics
    label, override, cfgd, seed, keep = job
    cfg = SimCfg()
    for part in ('plant', 'percep'):
        for k, v in (cfgd or {}).get(part, {}).items():
            setattr(getattr(cfg, part), k, v)
    overlays = None
    if isinstance(override, dict) and '__overlays__' in override:
        override = dict(override)
        overlays = override.pop('__overlays__')
    kw = {'overlays': overlays} if overlays else {}
    sim = Sim(_G['gt'], _G['fs'], override=override, cfg=cfg, seed=seed, bag_lib=_G['lib'], **kw)
    out = sim.run()
    m = metrics(out, sim.ref.L, s_end=_G['fs'])
    m.update(label=label, seed=seed, override=override)
    m['vertex_log'] = [l[1] for l in out['log'] if 'vertex' in l[1]]
    if keep:
        m['trace'] = out['trace'][out['trace'][:, 0] >= (out['t_move'] or 0.0)]
        m['t_move'] = out['t_move']
    return m


def run_jobs(name, jobs, workers=None, ctx=None):
    """ctx: a multiprocessing start method ('spawn' from a GUI thread), None = the default."""
    import multiprocessing as mp
    workers = workers or max(1, (os.cpu_count() or 2) - 1)
    pool_cls = mp.get_context(ctx).Pool if ctx else Pool
    with pool_cls(min(workers, len(jobs)), initializer=_init, initargs=(name,)) as pool:
        return pool.map(_one, jobs, chunksize=1)
