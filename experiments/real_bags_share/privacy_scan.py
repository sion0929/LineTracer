#!/usr/bin/env python3
"""Find personal / environment strings in the non-video part of the real bags.

Scans text files under the bag source tree (metadata.yaml, notes, recorder
logs, _info, sidecar logs), not the MCAP payloads.  Values in the output are
masked; the source tree is only read.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

PATTERNS = {
    'home_path': re.compile(r'/home/[A-Za-z0-9._-]+'),
    'other_local_path': re.compile(r'(?:/Users/|/media/|/mnt/|/ws/|~/)[^\s\'"]*'),
    'hostname': re.compile(r'\b(?:localhost(?:\.[A-Za-z0-9.-]+)?|hostname)\b'),
    'email': re.compile(r'\b[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b'),
    'ipv4': re.compile(r'\b(?:\d{1,3}\.){3}\d{1,3}\b'),
    'ai_tool_name': re.compile(r'\b(?:Claude|Codex|Gemini|ChatGPT|OpenAI|Anthropic)\b'),
}


def mask(kind: str, value: str) -> str:
    if kind == 'home_path':
        parts = value.split('/')
        if len(parts) > 2:
            return '/'.join(parts[:2] + ['<user>'] + parts[3:])
        return value
    if kind == 'other_local_path':
        return re.sub(r'/[^\s\'"]+', '/<path>', value)
    if kind == 'hostname':
        return '<host>' if value != 'hostname' else value
    if kind == 'email':
        local, _, domain = value.partition('@')
        return f'{local[:1]}***@***'
    if kind == 'ipv4':
        bits = value.split('.')
        return '.'.join(bits[:2] + ['***', '***'])
    if kind == 'ai_tool_name':
        return value[0] + '***'
    return '***'


def is_text(path: Path) -> bool:
    if path.suffix.lower() in {'.mcap', '.db3', '.png', '.jpg', '.jpeg', '.gif', '.bin'}:
        return False
    try:
        with path.open('rb') as fh:
            chunk = fh.read(4096)
        return b'\x00' not in chunk
    except OSError:
        return False


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default='experiments/real_bags_share/in/bags_ext')
    ap.add_argument('--out', default='experiments/real_bags_share/tmp/privacy_scan.json')
    args = ap.parse_args()

    root = Path(args.root)
    findings = {k: {'files': set(), 'lines': 0, 'examples': []} for k in PATTERNS}
    for path in sorted(root.rglob('*')):
        if not path.is_file() or not is_text(path):
            continue
        try:
            lines = path.read_text('utf-8', errors='replace').splitlines()
        except OSError:
            continue
        rel = path.relative_to(root).as_posix()
        for lineno, line in enumerate(lines, 1):
            for kind, pat in PATTERNS.items():
                for m in pat.finditer(line):
                    f = findings[kind]
                    f['files'].add(rel)
                    f['lines'] += 1
                    if len(f['examples']) < 5:
                        f['examples'].append({
                            'file': rel,
                            'line': lineno,
                            'masked': mask(kind, m.group(0)),
                        })

    out = {}
    for kind, f in findings.items():
        out[kind] = {
            'files': len(f['files']),
            'lines': f['lines'],
            'file_list': sorted(f['files']),
            'examples': f['examples'],
        }
    Path(args.out).write_text(json.dumps(out, indent=1, ensure_ascii=False) + '\n')
    for kind, f in out.items():
        print(f'{kind}: files={f["files"]} lines={f["lines"]}')
        for ex in f['examples'][:3]:
            print(f'  {ex["file"]}:{ex["line"]}  {ex["masked"]}')
    print(f'wrote {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
