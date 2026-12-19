"""Read-only MCAP timeline. No CAN, no publisher, no live calibration."""
from bisect import bisect_right
from math import hypot
import time
from imu_view import Gtk, Gdk, GLib, CSS, paint, title
from pose import angles
from pose_drawing import board, COLORS

LABELS={'TRACKING':'实时跟随','CALIBRATING':'静置校准','CAN_RETRY':'CAN 回复超时',
        'CAN_WAIT':'CAN 通信中断','IMU_WAIT':'传感器未就绪','SILENT':'暂无样本',
        'CAN_VERIFY':'CAN 恢复确认','IMU_VERIFY':'传感器恢复确认',
        'CAN_RESUMED':'CAN 已恢复','IMU_RESUMED':'传感器已恢复'}
OK,WAIT,LOSS='#007c71','#316ab8','#c45024'

def color(code):
    if code=='TRACKING': return OK
    return LOSS if code in ('CAN_RETRY','CAN_WAIT','IMU_WAIT','SILENT') else WAIT

class Timeline:
    def __init__(self,rows,raw,fused,state):
        self.segments=[]
        self.times=[]
        self.samples=[]
        self.counts={k:0 for k in (raw,fused,state)}
        self.events=[]
        first=None
        last=-10
        q=acc=None
        code='SILENT'
        def add(t,code,q,acc):
            self.times.append(t)
            self.samples.append((code,q,acc))
            if not self.segments or self.segments[-1][1]!=code:
                self.segments.append((t,code))
        for k,m,ns in rows:
            if first is None:first=ns
            t=(ns-first)*1e-9
            self.counts[k]+=1
            if t-last>.3 and (acc is not None or q is not None):
                code='SILENT'
                q=acc=None
                add(last+.3,code,q,acc)
            if k==state:
                code=m.data.partition(',')[0]
                self.events.append((t,code))
                if code!='TRACKING': q=acc=None
            else:
                last=t
                a=m.linear_acceleration
                acc=hypot(a.x,a.y,a.z)
                if k==fused:
                    o=m.orientation
                    q=(o.w,o.x,o.y,o.z)
                    code='TRACKING'
                elif code!='TRACKING':
                    code='CALIBRATING'
            add(t,code,q,acc)
        if not self.times: raise ValueError('此记录中没有 IMU 数据')
        self.duration=max(.01,self.times[-1])
        self.fault=next((t for t,c in self.events if c in ('CAN_WAIT','IMU_WAIT','CAN_RETRY')),None)
    def at(self,t):
        return self.samples[max(0,bisect_right(self.times,t)-1)]

class Viewer:
    def __init__(self,name,line):
        self.line=line
        self.playing=False
        self.rate=1.
        provider=Gtk.CssProvider()
        provider.load_from_data(CSS)
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(),provider,
                                                  Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        w=self.win=Gtk.Window(title='G431  |  ROS 2  ·  离线回放')
        w.set_default_size(970,630)
        w.set_size_request(845,570)
        w.set_position(Gtk.WindowPosition.CENTER)
        w.connect('destroy',lambda *_: Gtk.main_quit() if Gtk.main_level() else None)
        w.connect('key-press-event',self.key)
        root=Gtk.Box(orientation=Gtk.Orientation.VERTICAL,spacing=10)
        root.set_border_width(20)
        w.add(root)
        def bar():
            box=Gtk.Box(spacing=14)
            root.pack_start(box,False,False,0)
            return box
        def label(box,text,style='sub',expand=False):
            obj=Gtk.Label(label=text,xalign=0)
            obj.get_style_context().add_class(style)
            box.pack_start(obj,expand,expand,0)
            return obj
        head=bar()
        label(head,'姿态回放','title')
        label(head,'ROS 2   /   MCAP     ·     '+name,'sub',True)
        label(head,'离线  ·  不占用 CAN','tag')
        raw,fused,states=line.counts.values()
        label(bar(),'原始数据  %d     /     融合姿态  %d     /     状态事件  %d         %s'%(
            raw,fused,states,'本次记录包含主机模拟丢包' if name.startswith('can-demo-') else '按接收时序重放'))
        self.canvas=Gtk.DrawingArea()
        self.canvas.connect('draw',self.draw)
        root.pack_start(self.canvas,True,True,0)
        self.seek=Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL,0,line.duration,.005)
        self.seek.set_draw_value(False)
        self.seek.connect('value-changed',lambda *_: self.canvas.queue_draw())
        root.pack_start(self.seek,False,False,0)
        bottom=bar()
        def button(text,cb):
            b=Gtk.Button(label=text)
            b.connect('clicked',lambda *_:cb())
            bottom.pack_start(b,False,False,0)
            return b
        self.toggle_btn=button('播放',self.toggle)
        self.toggle_btn.get_style_context().add_class('go')
        button('回到开头',lambda:self.goto(0))
        button('定位中断',lambda:self.goto(line.fault)).set_sensitive(line.fault is not None)
        self.speed=button('1×',self.change_speed)
        label(bottom,'空格  播放 / 暂停      Esc  退出','sub',True)
        self.clock=label(bottom,'','sub')
        # Start the demonstration paused on the first available 3D pose.
        first_pose=next((t for t,row in zip(line.times,line.samples) if row[1]),0.)
        self.goto(first_pose if name.startswith('can-demo-') else 0.)
        w.show_all()
        GLib.timeout_add(32,self.update)

    def goto(self,t):
        self.playing=False
        self.toggle_btn.set_label('播放')
        self.seek.set_value(t)
        self.canvas.queue_draw()

    def key(self,win,event):
        if event.keyval==Gdk.KEY_Escape: win.close()
        elif event.keyval==Gdk.KEY_space: self.toggle()
        else:return False
        return True

    def change_speed(self):
        self.rate={1.:.5,.5:2.,2.:1.}[self.rate]
        self.speed.set_label('%g×'%self.rate)

    def toggle(self):
        if self.seek.get_value()>=self.line.duration-.001:self.seek.set_value(0)
        self.playing=not self.playing
        self.last=time.monotonic()
        self.toggle_btn.set_label('暂停' if self.playing else '播放')

    def update(self):
        if self.playing:
            now=time.monotonic()
            t=self.seek.get_value()+(now-self.last)*self.rate
            self.last=now
            if t>=self.line.duration:self.goto(self.line.duration)
            else:self.seek.set_value(t)
        return True

    def draw(self,area,c):
        w,h=area.get_allocated_width(),area.get_allocated_height()
        sw=w-277
        t=self.seek.get_value()
        self.clock.set_text('%05.2f  /  %05.2f s'%(t,self.line.duration))
        code,q,acc=self.line.at(t)
        paint(c,'#ffffff');c.paint()
        paint(c,'#e9eff5');c.rectangle(sw,0,w-sw,h-84);c.fill()
        title(c,20,13,LABELS.get(code,code),18,color(code),True)
        if q:
            board(c,q,sw*.5,(h-66)*.5,min(sw/5.4,(h-114)/4.2))
        else:
            text='姿态数据暂停' if color(code)==LOSS else '等待姿态校准'
            title(c,sw*.5-60,(h-100)*.5,text,20,color(code),True)
        att=angles(q) if q else None
        for i,lab in enumerate(('横滚   ROLL','俯仰   PITCH','相对偏航   YAW')):
            y=16+i*(h-136)/3
            title(c,sw+23,y,lab,13,COLORS[i],True)
            title(c,sw+23,y+20,('%+.1f°'%att[i] if att else '—'),26,'#17334b',True)
        title(c,sw+23,h-123,'加速度   '+('%.3f m/s²'%acc if acc is not None else '—'),14)
        for x,txt,col in [(20,'●  跟随',OK),(120,'●  校准 / 确认',WAIT),(260,'●  等待 / 中断',LOSS)]:
            title(c,x,h-70,txt,13,col,True)
        title(c,w-191,h-70,'拖动下方滑块查看任意时刻',12)
        parts=self.line.segments+[(self.line.duration,'')]
        scale=(w-40)/self.line.duration
        for (a,key),(b,_) in zip(parts,parts[1:]):
            paint(c,color(key));c.rectangle(20+scale*a,h-36,scale*(b-a)+.25,14);c.fill()
        paint(c,'#11283b');c.rectangle(18+scale*t,h-43,4,28);c.fill()

def show(name,rows,raw,fused,state):
    viewer=Viewer(name,Timeline(rows,raw,fused,state))
    Gtk.main()
