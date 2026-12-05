# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
The shipped R2 parameter files: localization_live.param.yaml against localization.param.yaml.

No node and no timing: the files are read from the source tree. The live file must be the default
file with only max_queued_frames changed, to a positive integer, while the default stays 0 (no
bound). Values are compared with their YAML type, so 10 against 10.0 (an integer where the node
declares a double, which fails its start) is a difference. Dropping itself is covered by
test_r2_input_queue.py.
"""
import os

import yaml

CONFIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')
DEFAULT_FILE = os.path.join(CONFIG_DIR, 'localization.param.yaml')
LIVE_FILE = os.path.join(CONFIG_DIR, 'localization_live.param.yaml')
QUEUE_KEY = ('/**', 'ros__parameters', 'max_queued_frames')


def flatten(node, prefix=()):
    """Return {key path: (type name, value)} for every leaf of a parsed YAML mapping."""
    if isinstance(node, dict):
        leaves = {}
        for key, value in node.items():
            leaves.update(flatten(value, prefix + (key,)))
        return leaves
    return {prefix: (type(node).__name__, node)}


def load(path):
    with open(path) as f:
        return flatten(yaml.safe_load(f))


def test_same_keys():
    default = load(DEFAULT_FILE)
    live = load(LIVE_FILE)
    assert QUEUE_KEY in default
    assert set(live) == set(default), (
        f'only in the live file: {sorted(set(live) - set(default))}; '
        f'only in the default file: {sorted(set(default) - set(live))}')


def test_only_the_queue_bound_differs():
    default = load(DEFAULT_FILE)
    live = load(LIVE_FILE)
    differing = sorted(key for key in set(default) & set(live) if default[key] != live[key])
    assert differing == [QUEUE_KEY]


def test_queue_bounds():
    default_type, default_value = load(DEFAULT_FILE)[QUEUE_KEY]
    live_type, live_value = load(LIVE_FILE)[QUEUE_KEY]
    assert (default_type, default_value) == ('int', 0)
    # bool is a subclass of int in Python; YAML true would load as one.
    assert live_type == 'int' and live_value > 0, f'max_queued_frames {live_value!r} ({live_type})'
