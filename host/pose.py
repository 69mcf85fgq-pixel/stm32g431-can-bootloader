"""G431 1.5/1.6. Sensor frame to Z-up, Hamilton quaternions (w,x,y,z)."""
import math as m
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
GESTURE = ROOT / 'evidence/imu-gesture.log'
LIVE = ROOT / 'logs/pose.log'


def sample(line):
    if not line.startswith(('IMU,','IMU1K,')):
        return None
    fields = list(map(int, line.rstrip().split(',')[1:]))
    if len(fields) != 8 or not 0 <= fields[0] < 65536 or not 0 <= fields[1] < 2**32:
        raise ValueError('样本格式错误')
    if not all(-32768 <= x <= 32767 for x in fields[2:]):
        raise ValueError('读数越界')
    return tuple(fields) + ((1000,) if line.startswith("IMU1K,") else ())


def samples(path):
    return [r for line in path.read_text(encoding='utf8').splitlines() if (r := sample(line))]


def mul(q, r):
    w,x,y,z = q
    a,b,c,d = r
    return (w*a-x*b-y*c-z*d, w*b+x*a+y*d-z*c,
            w*c-x*d+y*a+z*b, w*d+x*c-y*b+z*a)


def unit(v):
    n = m.hypot(*v)
    return tuple(x/n for x in v)


def delta(v):
    """Rotation vector in radians to quaternion."""
    a = m.hypot(*v)
    s = m.sin(a/2)/a if a else .5
    return (m.cos(a/2), *(s*x for x in v))


def matrix(q):
    w,x,y,z = q
    return ((1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)),
            (2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)),
            (2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)))


def angles(q):
    r = matrix(q)
    x,y,z = r[2]
    return tuple(map(m.degrees, (m.atan2(y,z), m.atan2(-x,m.hypot(y,z)),
                                 m.atan2(r[1][0],r[0][0]))))


def initial(a):
    x,y,z = a
    pitch = m.atan2(-x,m.hypot(y,z))
    return mul(delta((0,pitch,0)),delta((m.atan2(y,z),0,0)))


def cross(a,b):
    x,y,z = a
    u,v,w = b
    return y*w-z*v, z*u-x*w, x*v-y*u


class Pose:
    """Start at rest. Estimate bias once. No magnetometer, heading is relative."""
    def __init__(self, rest=2.0):
        self.rest = rest
        self.pending = deque()
        self.previous = self.bias = self.q = None
        self.t = self.hits = self.restarts = self.count = 0
        self.raw_norm = self.weight = 0
        self.warning = ''
        self.att = (0.,0.,0.)
        self.ready_at = None
        self.range_dps = None
        self.preview = self.filtered_acc = None

    def invalidate(self):
        rest, resets = self.rest, self.restarts+1
        self.__init__(rest)
        self.restarts = resets

    def add(self, r):
        seq,t,*v = r[:8]
        dps=1000 if len(r)==9 and r[8]==1000 else 250
        dt = 0.
        if self.previous is not None:
            ds = (seq-self.previous[0]) & 65535
            ms = (t-self.previous[1]) & 0xffffffff
            if dps!=self.range_dps or not (0 < ds < 32768 and 0 < ms <= 250):
                self.invalidate()
            else:
                dt = ms/1000.
        self.t += dt
        self.previous = seq,t
        self.count += 1
        a = tuple(x/16384 for x in v[:3])
        self.range_dps=dps
        g = tuple(x/(32.8 if dps==1000 else 131.) for x in v[3:])
        self.accel,self.gyro=a,g
        self.raw_norm = m.hypot(*a)
        clipped = any(x in (-32768,32767) for x in v)
        self.hits += int(clipped)
        self.warning = ''
        if self.bias is None:
            # UI-only tilt. Never seed gyro calibration or the fused pose with it.
            if .65 <= self.raw_norm <= 1.35:
                k = -m.expm1(-dt/.10)
                old = self.filtered_acc or a
                self.filtered_acc = tuple(o+k*(x-o) for o,x in zip(old,a))
                if m.hypot(*self.filtered_acc) > .4:
                    self.preview = initial(self.filtered_acc)
            self.pending.append((self.t, a+g))
            while len(self.pending)>1 and self.t-self.pending[1][0] >= self.rest-1e-6:
                self.pending.popleft()
            if self.t-self.pending[0][0] < self.rest-1e-6:
                return False
            columns = list(zip(*(p[1] for p in self.pending)))
            mean = [sum(c)/len(c) for c in columns]
            if (len(self.pending)<10 or not .88 < m.hypot(*mean[:3]) < 1.12
                    or any(max(c)-min(c)>.055 for c in columns[:3])
                    or any(max(c)-min(c)>1.6 for c in columns[3:])
                    or max(map(abs,mean[3:]))>12):
                self.warning = '静置波动偏大'
                return False
            self.bias = tuple(mean[3:])
            self.preview = self.filtered_acc = None
            self.q = initial(mean[:3])
            self.ready_at = self.t
            self.pending.clear()
        else:
            # Integrate body rates, then correct only the gravity direction.
            step = tuple(m.radians(x-b)*dt for x,b in zip(g,self.bias))
            prediction = unit(mul(self.q,delta(step)))
            self.weight = max(0., min(1., (.22-abs(self.raw_norm-1))/.14))
            if self.weight:
                e = cross(unit(a),matrix(prediction)[2])
                gain = -m.expm1(-2.5*self.weight*dt)
                prediction = unit(mul(prediction,delta(tuple(gain*x for x in e))))
            self.q = prediction
            if clipped:
                self.warning = '读数满量程'
            elif self.weight < .5:
                self.warning = '加速度干扰'
        self.att = angles(self.q)
        return True
