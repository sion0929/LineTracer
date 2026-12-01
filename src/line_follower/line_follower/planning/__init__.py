"""Planning plugins: lane map (from perception) -> local path (for control).

    rule  - map trace with path memory, gap bridging, finish T (original user algorithm)
    judge - planning team: rule + geometric finish-T check (planning/judge.py)
"""
from .base import Planner, path_len


def make_planner(name, node):
    if name == 'rule':
        from .rule import RulePlanner
        return RulePlanner(node)
    if name == 'judge' or name.startswith('judge:'):
        # 'judge:noblind,nomem,nofinish' switches single features off (paired ablations)
        from .judge import JudgePlanner
        return JudgePlanner(node, off=name.partition(':')[2])
    raise ValueError(f"unknown planner plugin '{name}' (use 'rule' or 'judge')")


__all__ = ['Planner', 'make_planner', 'path_len']
