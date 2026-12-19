"""Offline GTK smoke test. Requires K8C desktop and the bundled demo MCAP."""
from collections import deque
import threading
from studio import Studio, History, Gtk, GLib, BAGS
from studio_capture import Acquisition


def check():
    h=History()
    h.add(0,'raw',9.81)
    h.add(.001,'pose',(1.,0.,0.,0.))
    assert h.at(.2)[0]=='TRACKING'
    assert h.at(.4)==('SILENT',None,None)
    h.add(.5,'raw',9.81)
    assert h.at(.5)[1] is None
    for n in range(4000):
        h.add(1+n/20,'raw',9.81)
        h.trim()
    assert len(h.t)<=2800 and len(h.rows)==len(h.t)
    w=Acquisition.__new__(Acquisition)
    w.lock=threading.Lock()
    w.frames=deque(maxlen=80)
    w.skipped=0
    for n in range(100):w.push(n)
    assert w.pull()==list(range(20,100)) and not w.pull() and w.skipped==20
    print('PASS bounded history, latest preview, stale samples')
    ui=Studio()
    try:
        assert ui.pick.set_active_id('can-demo-2afe2fe918d9')
        assert ui.loaded and ui.data.total==209 and ui.data.fused==128
        for expected in ('CAN_RETRY','CAN_WAIT','CALIBRATING','TRACKING'):
            ui.jump_next()
            state,q,acc=ui.data.at(ui.now)
            assert state==expected and bool(q)==(state=='TRACKING')
            if state=='CALIBRATING':assert acc
        assert '2000.08 ms' in ui.data.report
        ui.faster()
        ui.toggle()
        assert ui.playing and ui.speed==2.
        ui.jump(0)
        assert not ui.playing and ui.now==0
        GLib.timeout_add(250,lambda: (ui.win.close(),False)[1])
        Gtk.main()
        print('PASS event navigation, raw recovery before pose, seek, speed and exit')
    finally:
        ui.quit()


if __name__=='__main__':check()
