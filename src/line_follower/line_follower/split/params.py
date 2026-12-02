"""Apply a follower_node params file to every split node.

The yaml files (config/rule.yaml, experiments/isaac/params/*.yaml) put the settings under
`follower_node:`. The split nodes have other names, so a copy is written with that section
merged into `/**` (all nodes; the follower_node values win over existing `/**` keys).
"""
import os
import re
import tempfile

import yaml

SECTIONS = ('follower_node', '/follower_node')
SPLIT_NODES = ('perception_node', 'map_node', 'planning_node', 'control_node')
SPLIT_NODES_WITH_PATH = ('perception_node', 'map_node', 'path_map_node', 'planning_node', 'control_node')


def to_all_nodes(data):
    """Params dict -> the same with the follower_node section moved into /**."""
    data = dict(data or {})
    merged = {}
    for key in ('/**',) + SECTIONS:
        section = data.pop(key, None) or {}
        merged.update(section.get('ros__parameters', {}) or {})
    out = {'/**': {'ros__parameters': merged}}
    out.update(data)
    return out


def write_all_nodes(path, out_dir=None):
    """Write the rewritten copy of the params file `path`; returns the new path."""
    with open(path) as f:
        data = yaml.safe_load(f)
    fd, out = tempfile.mkstemp(prefix='lf_split_', suffix='.yaml', dir=out_dir)
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(to_all_nodes(data), f, default_flow_style=None, sort_keys=False)
    return out


def fast_world_sdf(world_path, rtf, out_dir=None):
    """Write a copy of the world with physics real_time_factor set to `rtf`; returns its path.

    rtf=1.0 returns `world_path` unchanged; rtf=0 disables the cap (fastest possible);
    rtf=4.0 makes the (real_time_update_rate, real_time_factor) pair 4x real time.
    The original .sdf is never modified (worlds/ SHA256SUMS must stay valid).
    """
    rtf_val = float(rtf)
    if abs(rtf_val - 1.0) < 1e-6:
        return str(world_path)

    with open(world_path) as f:
        text = f.read()

    block_match = re.search(r'<physics\b.*?</physics>', text, re.S)
    block = block_match.group(0) if block_match else text
    step_match = re.search(r'<max_step_size>\s*([^<]+?)\s*</max_step_size>', block)
    step = float(step_match.group(1)) if step_match else 0.004

    def set_tag(block_text, tag, value):
        return re.sub(r'<%s>\s*[^<]*\s*</%s>' % (tag, tag),
                      '<%s>%s</%s>' % (tag, value, tag), block_text, count=1)

    if rtf_val <= 0.0:
        block = set_tag(block, 'real_time_factor', '0.0')
        block = set_tag(block, 'real_time_update_rate', '0')
    else:
        rate = int(round((1.0 / step) * rtf_val))
        block = set_tag(block, 'real_time_factor', rtf_val)
        block = set_tag(block, 'real_time_update_rate', rate)

    new_text = text[:block_match.start()] + block + text[block_match.end():] \
        if block_match else block

    fd, out = tempfile.mkstemp(prefix='lf_world_', suffix='.sdf', dir=out_dir)
    with os.fdopen(fd, 'w') as f:
        f.write(new_text)
    return out


def uses_path_map_node(paths, extra_args=()):
    """Do the given params files / command-line args enable the separate path_map_node?"""

    def as_bool(value):
        if isinstance(value, str):
            return value.strip().lower() in ('true', '1', 'yes', 'on')
        return bool(value)

    value = False
    for path in paths or ():
        try:
            with open(path) as f:
                data = yaml.safe_load(f)
        except (OSError, yaml.YAMLError):
            continue
        params = to_all_nodes(data).get('/**', {}).get('ros__parameters', {})
        if 'use_path_map_node' in params:
            value = as_bool(params['use_path_map_node'])
    for arg in extra_args or ():
        text = str(arg)
        if text.startswith('use_path_map_node:='):
            value = as_bool(text.split(':=', 1)[1])
    return value


def split_nodes(paths=(), extra_args=()):
    """The split node names to start (includes path_map_node when use_path_map_node is on)."""
    return SPLIT_NODES_WITH_PATH if uses_path_map_node(paths, extra_args) else SPLIT_NODES
