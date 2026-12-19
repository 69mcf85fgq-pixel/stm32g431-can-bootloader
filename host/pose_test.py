"""Deterministic kinematics, recorded gesture and still-sensor checks."""
import math
from pose import Pose, GESTURE, ROOT, samples, sample, delta, matrix, angles, initial

for degrees in ((0,0),(30,0),(-45,0),(0,60),(0,-33),(15,35)):
    r,p = map(math.radians,degrees)
    gravity = (-math.sin(p),math.sin(r)*math.cos(p),math.cos(r)*math.cos(p))
    assert math.dist(angles(initial(gravity)), (*degrees,0)) < 1e-6
    assert math.dist(matrix(initial(gravity))[2],gravity) < 1e-6

def point(k, a=(0,0,1), g=(0,0,0)):
    return ((65530+k)&65535,(2**32-500+k*100)&0xffffffff,
            *(round(x*16384) for x in a), *(round(x*131) for x in g))

for axis in range(3):
    f = Pose()
    for k in range(21):
        f.add(point(k))
    assert f.bias == (0,0,0) and f.restarts==0
    for k in range(1,11):
        rate = [0.,0.,0.]
        rate[axis] = 40
        gravity = matrix(delta(tuple(math.radians(x)*k/10 for x in rate)))[2]
        f.add(point(20+k,gravity,rate))
    assert math.dist(f.att,rate)<.02
    if axis==0:
        f.add(point(31,(1.4,0,1)))
        assert f.weight==0 and abs(f.att[0]-40)<.02
        for k in range(32,72):
            f.add(point(k))
        assert abs(f.att[0])<.02
    f.add(point(100))
    assert f.q is None and f.restarts==1

p = Pose()
for k in range(30):
    assert not p.add(point(k,g=(0,(-1)**k*3,0)))
for k in range(30,52):
    p.add(point(k))
assert p.bias is not None
for line in ('IMU,1,2,3','IMU,1,2,3,4,5,6,7,-32769'):
    try:
        sample(line)
    except ValueError:
        continue
    raise AssertionError('invalid input accepted')
print('PASS static signs, 3-axis rotations, correction, acceleration rejection, wrap, dropout, calibration, invalid values')
for path,rest,n,hits in [(GESTURE,1.2,200,3),(ROOT/'evidence/pose-still.log',2,600,0)]:
    p=Pose(rest)
    out=[]
    for s in samples(path):
        if p.add(s):
            out.append(p.att)
            assert abs(math.hypot(*p.q)-1)<1e-9
    assert p.count==n and p.hits==hits and p.restarts==0 and abs(p.ready_at-rest)<.001
    ranges=[max(x)-min(x) for x in zip(*out)]
    if hits:
        assert ranges[1]>40
    else:
        assert max(ranges)<1
    print('PASS',path.name,n,'bias',*[round(x,4) for x in p.bias],
          'range_deg',*[round(x,3) for x in ranges],'endpoints',hits)

# Motion from the very first frame: preview is not a calibration.
p=Pose()
pitch=[]
initial_motion=samples(ROOT/'evidence/pose-early-move.log')
for s in initial_motion:
    assert not p.add(s) and p.q is None and p.bias is None
    if p.preview:
        pitch.append(angles(p.preview)[1])
assert len(initial_motion)==590 and p.hits==10 and max(pitch)-min(pitch)>25
seq,t=initial_motion[-1][:2]
for i in range(1,61):
    p.add((seq+i,t+i*50,0,0,16384,-616,-183,-63))
assert p.q and p.bias and p.preview is None and math.hypot(*p.att)<.01
print('PASS early movement, preview pitch span %.1f deg, synthetic rest -> calibrated'% (max(pitch)-min(pitch)))

p=Pose()
p.add(sample('IMU,9,100,0,0,16384,1310,-1310,0'))
assert p.gyro==(10,-10,0)
p.add(sample('IMU1K,10,150,0,0,16384,328,-328,0'))
assert p.gyro==(10,-10,0) and p.restarts==1 and p.q is None
assert p.accel==(0,0,1)
print('PASS legacy 250 and wide 1000 dps scale, reset when switching')
