"""K8C desktop check. Real CAN, local synthetic sensor or reply loss."""
import sys
import time

can_test='--can' in sys.argv
prefix='can-recovery-' if can_test else 'recovery-'
sys.argv.append('can-recovery-test' if can_test else 'pose-recovery-test')
from pose_view import App, GLib, Gdk
from imu_ros import rclpy, Imu, RAW, FUSED, qos

app = App()
ctx = GLib.MainContext.default()
listener = None
times = {RAW: [], FUSED: []}
phase = None
pause = resumed = None
shots = set()
offline = False
counts = None
start = time.monotonic()
owner = None

def record(name, msg):
    t = msg.header.stamp
    times[name].append(t.sec*10**9+t.nanosec)

def shot(name):
    w = app.win.get_window()
    image = Gdk.pixbuf_get_from_window(w, 0, 0, w.get_width(), w.get_height())
    image.savev('logs/'+prefix+name+'.png', 'png', [], [])
    shots.add(name)

try:
    while time.monotonic()-start < 22:
        for _ in range(10):
            if not ctx.pending():
                break
            ctx.iteration(False)
        if not app.child:
            if owner is not None:
                raise RuntimeError(app.hint.get_text())
            time.sleep(.005)
            continue
        if listener is None:
            assert app.bridge
            owner = app.child.proc.pid
            listener = rclpy.create_node('imu_recovery_check')
            for topic in times:
                listener.create_subscription(Imu,topic,lambda m,k=topic: record(k,m),qos)
        for _ in range(4):
            rclpy.spin_once(listener,timeout_sec=0.)
        assert app.child.proc.pid==owner and app.child.proc.poll() is None
        now=time.monotonic()
        current=app.status.get_text()
        if current!=phase:
            print('%.3fs'% (now-start),current,'raw',len(times[RAW]),'fused',len(times[FUSED]))
            phase=current
        if app.paused:
            assert not app.history and not app.p.q and not app.p.preview
            if pause is None:
                pause=now
                assert times[FUSED], 'hold still before fault'
            if current=='CAN 通信中断':
                offline=True
            if now-pause>.4:
                observed=(len(times[RAW]),len(times[FUSED]))
                if counts is None:
                    counts=observed
                assert counts==observed, 'old data published while offline'
            if now-pause>.6 and 'wait' not in shots and (not can_test or offline):
                shot('wait')
        if app.recovered and not app.paused:
            if resumed is None:
                resumed=now
                assert not app.p.q and not app.p.bias
            if app.p.q and now-resumed>2.8:
                shot('live')
                break
        time.sleep(.004)
    assert shots=={'wait','live'} and app.child.outages==app.child.recoveries==1
    assert can_test==offline and counts and app.p.restarts==1 and app.p.q
    assert resumed-pause>(2.5 if can_test else 2.9)
    # Check DDS timestamps independently of UI activity and GTK scheduling.
    after={}
    for name,seq in times.items():
        gaps=[(b-a)/1e9 for a,b in zip(seq,seq[1:])]
        assert min(gaps)>0 and sum(x>1.5 for x in gaps)==1
        cut=gaps.index(max(gaps))+1
        after[name]=seq[cut:]
        print(name,'gap %.3fs'%max(gaps),'before',cut,'after',len(after[name]))
        assert max(gaps)>3 and cut>=10 and len(after[name])>=5
    lag=(after[FUSED][0]-after[RAW][0])/1e9
    assert 1.90<=lag<3.0 and after[FUSED][0] in after[RAW]
    print('PASS', 'CAN reply loss' if can_test else 'IMU NO_ACK',
          'unchanged PID, no stale messages, new calibration %.3fs'%lag)
finally:
    if listener is not None:
        listener.destroy_node()
    app.shutdown()
