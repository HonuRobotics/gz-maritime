# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Shared plumbing for the tests of the examples.

The examples are run as installed, the way `ros2 run gz_sonar <name>` runs
them, so a test sees what a user sees: the exit code, what is printed and
the files written. Some need a sonar in a running Gazebo; the server is
started here headless, on a gz-transport partition of its own, and stopped
with everything it started when the tests that asked for it are done.
"""

import json
import os
from pathlib import Path
import shutil
import signal
import struct
import subprocess
import sys
import time
import uuid

from ament_index_python.packages import get_package_prefix
import matplotlib.image
import numpy as np
import pytest

PREFIX = Path(get_package_prefix('gz_sonar'))
EXAMPLES = PREFIX / 'lib' / 'gz_sonar'
WORLDS = Path(__file__).resolve().parent / 'worlds'
# Sets SIGINT to its default, then becomes the command given.
WITH_SIGINT = ('import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); '
               'os.execv(sys.argv[1], sys.argv[1:])')


def run_example(name, *args, check=True, timeout=60, **kwargs):
    """
    Run an example to its end and return the finished process.

    With `check`, the example must exit with 0. `kwargs` go to
    subprocess.run (env, cwd).
    """
    out = subprocess.run([str(EXAMPLES / name), *(str(a) for a in args)],
                         capture_output=True, text=True, timeout=timeout, **kwargs)
    if check:
        assert out.returncode == 0, f'{name} exited with {out.returncode}:\n{out.stderr}'
    return out


def start_example(name, *args, **kwargs):
    """
    Start an example that runs until it is stopped; return the process.

    It gets a process group of its own. SIGINT is set back to its default
    in it: a runner started in the background of a shell ignores SIGINT,
    its children inherit that, and Python then never raises
    KeyboardInterrupt, so the Ctrl-C the example documents would do nothing.
    """
    return subprocess.Popen(
        [sys.executable, '-c', WITH_SIGINT, str(EXAMPLES / name), *(str(a) for a in args)],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True,
        **kwargs)


def stop_process_group(proc, sig=signal.SIGTERM, grace=10):
    """Signal a process group and reap its leader; SIGKILL what does not stop."""
    try:
        os.killpg(proc.pid, sig)
        proc.wait(timeout=grace)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=10)


def poll_until(condition, timeout, message, interval=0.1):
    """Poll `condition()` until true; fail with `message` after `timeout` s."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(interval)
    pytest.fail(message() if callable(message) else message)


def gz(env, *args, timeout=15):
    """Run the gz command line tool; return what it printed, or '' if it failed."""
    try:
        out = subprocess.run(['gz', *args], env=env, capture_output=True, text=True,
                             timeout=timeout)
    except subprocess.TimeoutExpired:
        return ''
    return out.stdout if out.returncode == 0 else ''


def has_subscriber(env, topic):
    """Return whether gz-transport reports a subscriber on a topic."""
    return 'Subscribers [' in gz(env, 'topic', '-i', '-t', topic)


def start_server(request, tmp_path_factory, world, topics, paused=False):
    """
    Start a headless Gazebo server on a test world; return its environment.

    The environment carries the partition, so anything run with it reaches
    this server and no other. The server is ready when it advertises
    `topics`, and is stopped when the requesting fixture's scope ends; the
    end of its log is printed then, to explain a failure.
    """
    if shutil.which('gz') is None:
        pytest.fail('the gz command line tool is not available: the tests cannot run')
    env = dict(os.environ, GZ_PARTITION=f'gz_sonar_{uuid.uuid4().hex[:8]}')
    # This build's system ahead of an installed copy the environment may reach.
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(
        filter(None, [str(PREFIX / 'lib'), env.get('GZ_SIM_SYSTEM_PLUGIN_PATH')]))
    log_path = tmp_path_factory.mktemp('server') / 'server.log'
    cmd = ['gz', 'sim', '-s', '--headless-rendering', '-v', '3']
    if not paused:
        cmd.append('-r')
    with open(log_path, 'w') as log:
        proc = subprocess.Popen([*cmd, str(WORLDS / world)], env=env, start_new_session=True,
                                stdout=log, stderr=subprocess.STDOUT)

    def log_tail(lines=40):
        return ''.join(log_path.read_text().splitlines(keepends=True)[-lines:])

    def teardown():
        stop_process_group(proc)
        print(f'\n--- server output tail ({log_path}) ---\n{log_tail()}')

    request.addfinalizer(teardown)

    def ready():
        if proc.poll() is not None:
            pytest.fail(f'the server exited during startup:\n{log_tail()}')
        listed = gz(env, 'topic', '-l').split()
        return all(t in listed for t in topics)

    poll_until(ready, 120, lambda: f'the server never advertised {topics}:\n{log_tail()}',
               interval=0.5)
    return env


def resume(env, world):
    """Start a paused world running."""
    reply = gz(env, 'service', '-s', f'/world/{world}/control',
               '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '5000', '--req', 'pause: false')
    assert 'data: true' in reply, f'the world did not resume: {reply!r}'


def read_png(path):
    """Return a PNG file's pixels as a (height, width, channels) array."""
    assert Path(path).read_bytes()[:8] == b'\x89PNG\r\n\x1a\n', f'{path} is not a PNG'
    return matplotlib.image.imread(str(path))


def write_box_glb(path, size):
    """
    Write a box centered on the origin as a binary glTF file.

    `size` is in glTF's axes (x right, y up, z forward). Positions are
    float32 and indices uint16, each in a buffer view of its own, the
    layout the wreck's own meshes use.
    """
    hx, hy, hz = (s / 2 for s in size)
    corners = np.array([[x, y, z] for x in (-hx, hx) for y in (-hy, hy) for z in (-hz, hz)],
                       dtype='<f4')
    faces = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                      [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]],
                     dtype='<u2')
    binary = corners.tobytes() + faces.tobytes()
    gltf = {
        'asset': {'version': '2.0'},
        'buffers': [{'byteLength': len(binary)}],
        'bufferViews': [
            {'buffer': 0, 'byteLength': corners.nbytes},
            {'buffer': 0, 'byteOffset': corners.nbytes, 'byteLength': faces.nbytes}],
        'accessors': [
            {'bufferView': 0, 'componentType': 5126, 'count': len(corners), 'type': 'VEC3',
             'min': corners.min(0).tolist(), 'max': corners.max(0).tolist()},
            {'bufferView': 1, 'componentType': 5123, 'count': faces.size, 'type': 'SCALAR'}],
        'meshes': [{'primitives': [{'attributes': {'POSITION': 0}, 'indices': 1}]}],
    }
    text = json.dumps(gltf).encode()
    text += b' ' * (-len(text) % 4)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(
        struct.pack('<4sII', b'glTF', 2, 12 + 8 + len(text) + 8 + len(binary))
        + struct.pack('<I4s', len(text), b'JSON') + text
        + struct.pack('<I4s', len(binary), b'BIN\x00') + binary)
