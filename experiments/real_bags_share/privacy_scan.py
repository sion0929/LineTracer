#!/usr/bin/env python3
"""Find personal / environment strings in the shared real bags.

By default this scans text files under the target tree (metadata.yaml, notes,
recorder logs, sidecars).  With ``--mcap`` it also opens every MCAP and scans
schema text, channel metadata, the MCAP header and the printable ASCII runs in
message payloads, so CDR string fields are covered too.

Values in the output are masked; the source tree is only read.
"""
from __future__ import annotations

import argparse
import getpass
import json
import re
import socket
import sys
from pathlib import Path

from mcap.records import Channel, Header, Message, Metadata, Schema
from mcap.stream_reader import StreamReader

PATTERNS = {
    'home_path': re.compile(r'/home/[A-Za-z0-9._-]+'),
    'other_local_path': re.compile(
        r'(?:/Users/|/media/|/mnt/|/ws/)[A-Za-z0-9._-]+[^\s\'"]*'),
    'tilde_home': re.compile(r'~/[A-Za-z0-9._-]+[^\s\'"]*'),
    'hostname': re.compile(r'\b(?:localhost(?:\.[A-Za-z0-9.-]+)?|hostname)\b'),
    'email': re.compile(r'\b[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b'),
    'ipv4': re.compile(r'\b(?:\d{1,3}\.){3}\d{1,3}\b'),
    'mac': re.compile(r'\b(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}\b'),
    'ai_tool_name': re.compile(
        r'\b(?:Claude|Codex|Gemini|ChatGPT|OpenAI|Anthropic)\b'),
}
PRINTABLE = re.compile(rb'[\x09\x0a\x0d\x20-\x7e]{4,}')


def mask(kind: str, value: str) -> str:
    if kind in ('home_path', 'known_user_path'):
        return re.sub(r'/(?:home|media)/[^/\s\'"]+', r'/<user>', value)
    if kind == 'tilde_home':
        return '~/<path>'
    if kind in ('other_local_path',):
        return re.sub(r'/[^\s\'"]+', '/<path>', value)
    if kind in ('hostname', 'known_host'):
        return '<host>'
    if kind == 'known_user_name':
        return '<user>'
    if kind == 'email':
        local, _, _domain = value.partition('@')
        return f'{local[:1]}***@***'
    if kind == 'ipv4':
        bits = value.split('.')
        return '.'.join(bits[:2] + ['***', '***'])
    if kind == 'mac':
        return value[:2] + ':***'
    if kind == 'ai_tool_name':
        return value[0] + '***'
    return '***'


def is_text(path: Path) -> bool:
    if path.suffix.lower() in {'.mcap', '.db3', '.png', '.jpg', '.jpeg',
                               '.gif', '.bin'}:
        return False
    try:
        with path.open('rb') as fh:
            chunk = fh.read(4096)
        return b'\x00' not in chunk
    except OSError:
        return False


def discover_identities(source_root: Path | None):
    """Collect local host/user tokens without printing their values."""
    hosts = {socket.gethostname(), 'localhost'}
    users = {getpass.getuser()}
    if source_root is None:
        return hosts, users
    for path in sorted(source_root.rglob('*')):
        if not path.is_file():
            continue
        if path.suffix.lower() not in {
                '.json', '.log', '.txt', '.csv', '.md', '.py', '.sh',
                '.yaml', '.yml'}:
            continue
        try:
            text = path.read_text('utf-8', errors='replace')
        except OSError:
            continue
        for m in re.finditer(r'/(?:home|media)/([A-Za-z0-9._-]+)', text):
            user = m.group(1)
            if user:
                users.add(user)
        if path.name == 'run_metadata.json':
            try:
                data = json.loads(text)
            except json.JSONDecodeError:
                continue
            host = data.get('environment', {}).get('hostname')
            if host:
                hosts.add(host)
    hosts = {h for h in hosts if h and len(h) >= 3}
    users = {u for u in users if u}
    return hosts, users


def build_patterns(hosts, users):
    pats = dict(PATTERNS)
    if hosts:
        alt = '|'.join(sorted(re.escape(h) for h in hosts))
        pats['known_host'] = re.compile(r'\b(?:' + alt + r')\b')
    if users:
        alt = '|'.join(sorted(re.escape(u) for u in users))
        pats['known_user_path'] = re.compile(
            r'/(?:home|media)/(?:' + alt + r')\b[^\s\'"]*')
        token_users = sorted(u for u in users if len(u) >= 4)
        if token_users:
            talt = '|'.join(re.escape(u) for u in token_users)
            pats['known_user_name'] = re.compile(r'\b(?:' + talt + r')\b')
    return pats


def new_findings(pats):
    return {k: {'files': set(), 'lines': 0, 'examples': []} for k in pats}


def record(findings, kind, rel: str, line_no: int | None, value: str,
           where: str = ''):
    f = findings[kind]
    f['files'].add(rel)
    f['lines'] += 1
    if len(f['examples']) < 5:
        ex = {'file': rel, 'masked': mask(kind, value)}
        if line_no is not None:
            ex['line'] = line_no
        if where:
            ex['where'] = where
        f['examples'].append(ex)


def scan_line(findings, pats, text: str, rel: str, line_no=None, where='',
              skip=()):
    for kind, pat in pats.items():
        if kind in skip:
            continue
        for m in pat.finditer(text):
            record(findings, kind, rel, line_no, m.group(0), where)


def scan_mcap(findings, pats, path: Path, rel: str):
    channel_topic = {}
    try:
        fh = path.open('rb')
    except OSError:
        return
    with fh:
        try:
            for rec in StreamReader(fh).records:
                if isinstance(rec, Schema):
                    text = rec.data.decode('utf-8', errors='replace')
                    scan_line(findings, pats, text, rel,
                              where='schema:' + rec.name, skip=('tilde_home',))
                elif isinstance(rec, Channel):
                    channel_topic[rec.id] = rec.topic
                    blob = rec.topic + '\n' + '\n'.join(
                        f'{k}={v}' for k, v in rec.metadata.items())
                    scan_line(findings, pats, blob, rel,
                              where='channel:' + rec.topic,
                              skip=('tilde_home',))
                elif isinstance(rec, Message):
                    topic = channel_topic.get(rec.channel_id, '?')
                    for m in PRINTABLE.finditer(rec.data):
                        scan_line(findings, pats,
                                  m.group(0).decode('ascii', 'replace'),
                                  rel, where='message:' + topic,
                                  skip=('tilde_home',))
                elif isinstance(rec, Metadata):
                    blob = rec.name + '\n' + '\n'.join(
                        f'{k}={v}' for k, v in rec.metadata.items())
                    scan_line(findings, pats, blob, rel, where='metadata',
                              skip=('tilde_home',))
                elif isinstance(rec, Header):
                    scan_line(findings, pats,
                              f'{rec.profile}\n{rec.library}', rel,
                              where='header', skip=('tilde_home',))
        except Exception as exc:  # noqa: BLE001 - report truncated MCAP
            print(f'  mcap scan stopped in {rel}: {type(exc).__name__}',
                  file=sys.stderr)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default='experiments/real_bags_share/in/bags_ext')
    ap.add_argument('--out',
                    default='experiments/real_bags_share/tmp/privacy_scan.json')
    ap.add_argument('--mcap', action='store_true',
                    help='also scan MCAP schemas, metadata and payload strings')
    ap.add_argument('--discover-from', default=None,
                    help='tree whose logs/metadata supply host and user tokens')
    ap.add_argument('--strict', action='store_true',
                    help='exit 1 when any finding is present')
    args = ap.parse_args()

    root = Path(args.root)
    source = Path(args.discover_from) if args.discover_from else None
    if source is None and (root / 'in' / 'bags_ext').exists():
        source = root / 'in' / 'bags_ext'
    hosts, users = discover_identities(source)
    pats = build_patterns(hosts, users)
    findings = new_findings(pats)

    for path in sorted(root.rglob('*')):
        if not path.is_file():
            continue
        rel = path.relative_to(root).as_posix()
        if path.suffix.lower() == '.mcap':
            if args.mcap:
                scan_mcap(findings, pats, path, rel)
            continue
        if not is_text(path):
            continue
        try:
            lines = path.read_text('utf-8', errors='replace').splitlines()
        except OSError:
            continue
        for lineno, line in enumerate(lines, 1):
            scan_line(findings, pats, line, rel, lineno)

    out = {}
    total = 0
    for kind, f in findings.items():
        out[kind] = {
            'files': len(f['files']),
            'lines': f['lines'],
            'file_list': sorted(f['files']),
            'examples': f['examples'],
        }
        total += f['lines']
    out['_total'] = total
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(
        json.dumps(out, indent=1, ensure_ascii=False) + '\n')
    for kind, f in out.items():
        if kind == '_total':
            continue
        print(f'{kind}: files={f["files"]} lines={f["lines"]}')
        for ex in f['examples'][:3]:
            loc = ex.get('where') or ex.get('line')
            print(f'  {ex["file"]} [{loc}] {ex["masked"]}')
    print(f'total findings: {total}')
    print(f'wrote {args.out}')
    if args.strict and total:
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
