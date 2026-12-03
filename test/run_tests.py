#!/usr/bin/env python3
"""Run host tests only; never opens a serial port or flashes hardware."""
from pathlib import Path
import argparse
import subprocess
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument('--trace', type=Path, help='Optional CSV from successful goto bypass')
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
flags = ['gcc', '-std=c11', '-Wall', '-Wextra', '-Wpedantic', '-Werror',
         '-fsanitize=undefined', '-fno-sanitize-recover=undefined']
sources = ['Src/pid.c', 'Src/odom.c', 'Src/nav.c', 'Src/avoidance.c']

def run(command):
    subprocess.run(list(map(str, command)), cwd=root, check=True)

with tempfile.TemporaryDirectory(prefix='wheel-loader-tests-') as tmp:
    tmp = Path(tmp)
    on = ['-DUSE_ULTRASONIC=1']                   # sensor/bypass code is tested even while config.h switches it off
    run(flags + ['-IInc', 'test/sim.c'] + sources + ['-lm', '-o', tmp / 'regression'])
    run(flags + on + ['-IInc', 'test/avoid_sim.c'] + sources + ['-lm', '-o', tmp / 'avoid'])
    run(flags + on + ['-Itest/mock', '-IInc', 'test/ultrasonic_test.c', 'Src/ultrasonic.c', '-lm', '-o', tmp / 'ultrasonic'])
    run([tmp / 'regression'])
    run([tmp / 'ultrasonic'])
    modes = ['boundary','goto','go','auto','slow','rotated','close','end','glitch','gone','second','cancel']
    for mode in modes:
        command = [tmp / 'avoid', mode]
        if mode == 'goto' and args.trace:
            command.append(args.trace.resolve())
        run(command)
print('ALL HOST TESTS PASSED: regression, sensor driver, 12 avoidance scenarios')
