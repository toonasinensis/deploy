"""Check Box-v15 torque-speed breakpoints, braking and reversible switching."""
import argparse
import json
from pathlib import Path
import subprocess

p = argparse.ArgumentParser()
p.add_argument('--binary', type=Path, required=True)
p.add_argument('--bundle', type=Path, required=True)
p.add_argument('--curves', type=Path, required=True)
a = p.parse_args()
meta = json.loads((a.bundle / 'actor.json').read_text())
names = meta['joint_names']
j = names.index('leg_l1_joint')
home = meta['default_joint_position_rad']
process = subprocess.Popen([str(a.binary), str(a.bundle), str(a.curves)],
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
def call(data):
    process.stdin.write(json.dumps(data)+'\n')
    process.stdin.flush()
    return json.loads(process.stdout.readline())
def torque(speed, direction):
    dq = [0.] * len(names)
    dq[j] = speed
    target = list(home)
    target[j] += direction * 1000.
    return call(dict(op='torque', q=home, dq=dq, quat=[1,0,0,0], gyro=[0,0,0], target=target))['torque'][j]
try:
    assert abs(torque(10.471975511965976, 1)-150.) < 1e-8
    call(dict(op='torque_speed', enabled=True))
    assert abs(torque(0., 1)-128.) < 1e-8
    assert abs(torque(10.471975511965976, 1)-59.3) < 1e-8
    assert abs(torque(-10.471975511965976, -1)+59.3) < 1e-8
    assert abs(torque(10.471975511965976, -1)+150.) < 1e-8
    assert abs(torque(-10.471975511965976, 1)-150.) < 1e-8
    assert abs(torque((7.330382858376184+8.377580409572781)/2, 1)-121.) < 1e-8
    assert abs(torque(14.660765716752367, 1)) < 1e-8
    call(dict(op='torque_speed', enabled=False))
    assert abs(torque(10.471975511965976, 1)-150.) < 1e-8
    print('PASS: breakpoint, interpolation, both signs, braking, end speed, off/on/off')
finally:
    process.stdin.close()
    assert process.wait(timeout=10) == 0
