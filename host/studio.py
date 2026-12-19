"""G431 workbench. One live CAN owner, independent ROS recorder, read-only MCAP."""
import io
import os
import signal
import subprocess
import time
from bisect import bisect_right
from contextlib import redirect_stdout
from math import hypot, pi

from imu_view import Gtk, GLib, Gdk, Pango, paint, title
from pose import ROOT, angles
from studio_capture import Acquisition, Frame
from pose_drawing import board
from imu_bag import RAW, FUSED, STATE, BAGS, LATEST, read, stamp
from bag_view import LABELS
from bag_report import analyze, describe

INK, MUTED, GREEN, BLUE, ORANGE = '#152f43','#516b80','#00766c','#2d61c9','#bc501c'
GRID = '#dce6ec'
CSS = b"""
window.station { background:#eef3f6; color:#193448; font:14px "Noto Sans CJK SC"; }
.station .mast {background:#102d40; padding:12px 20px; color:white;}
.station .mast label {color:white;}
.station .mast .brand {font-size:21px;font-weight:800;}
.station .mast .model {color:#abd0d8;font-size:13px;}
.station .mast .mode {background:#254b5b; color:#86ebd6; padding:6px 13px; border-radius:6px; font-weight:bold;}
.station button {background:#fff; border:1px solid #d3e1e9; border-radius:7px; color:#173c52;
  box-shadow:none; text-shadow:none; padding:6px 13px; font-weight:bold; min-height:21px;}
.station button:hover {border-color:#0d9589; background:#e7faf6;}
.station button:disabled {background:#edf2f5;color:#859aaa;}
.station button.primary {background:#00756b;color:white;border-color:#00756b;}
.station button.primary:hover {background:#00574f;}
.station button.stop {background:#b5442e;color:white;border-color:#b5442e;}
.station .note {color:#4d6678;font-size:13px;}
.station .clock {font-family:monospace;font-weight:bold;}
.station scale {padding:3px 10px;}
.station scale highlight {background:#008475;}
.station scale slider {background:#00756b; border-color:white;}
.station textview text {background:white;color:#15394c;}
"""

def shade(code):
    if code=='TRACKING': return GREEN
    if code in ('CAN_RETRY','CAN_WAIT','IMU_WAIT','SILENT'): return ORANGE
    return BLUE


class History:
    def __init__(self):
        self.t=[]
        self.rows=[]
        self.raw=[]
        self.trace=[]
        self.state='IDLE'
        self.q=self.a=None
        self.last=-10
        self.last_q=-10
        self.total=self.fused=0
        self.events=[]
        self.marks=[]

    def add(self,t,kind,value):
        if kind=='state':
            self.state=value
            if value!='TRACKING':
                self.q=None
            if value not in ('TRACKING','CALIBRATING','IMU_RESUMED','CAN_RESUMED'):
                self.a=None
            if not self.events or self.events[-1][1]!=value:
                self.events.append((t,value))
        elif kind=='raw':
            self.last=t
            self.a=value
            self.total+=1
            self.raw.append(t)
            if self.q is None or t-self.last_q>.30:
                self.q=None
                self.state='CALIBRATING'
        else:
            self.fused+=1
            self.q=value
            self.last_q=t
            self.state='TRACKING'
            self.trace.append((t,angles(value)))
        self.t.append(t)
        self.rows.append((self.state,self.q,self.a,self.last,self.last_q))

    def trim(self):
        # Retain a bounded live history. Recorded MCAPs have their own 300 s limit.
        if len(self.t)>2800:
            del self.t[:800]
            del self.rows[:800]
            self.raw=self.raw[-1000:]
            self.trace=self.trace[-1000:]
            self.events=self.events[-120:]

    def at(self,t):
        i=bisect_right(self.t,t)-1
        if i<0:return 'IDLE',None,None
        code,q,a,last,lq=self.rows[i]
        if code in ('TRACKING','CALIBRATING') and t-max(last,lq)>.30:
            return 'SILENT',None,None
        if code=='TRACKING' and (not q or t-lq>.30):
            return 'CALIBRATING',None,a
        return code,q,a

    @classmethod
    def load(cls,path):
        h=cls()
        origin=None
        rows=[]
        for k,m,t in read(path):
            if origin is None:origin=t
            sec=(t-origin)/1e9
            if k==STATE:
                code=m.data.partition(',')[0]
                h.add(sec,'state',code)
                rows.append((code,t,None))
            elif k==RAW:
                a=m.linear_acceleration
                h.add(sec,'raw',hypot(a.x,a.y,a.z))
                rows.append(('RAW',t,stamp(m)))
            else:
                o=m.orientation
                h.add(sec,'pose',(o.w,o.x,o.y,o.z))
                rows.append(('FUSED',t,stamp(m)))
        if not h.raw:raise ValueError('记录中没有 IMU 原始数据')
        _,events=analyze(rows)
        for e in events:
            for key,text in [('CAN_RETRY','首次重试'),('CAN_WAIT','确认中断'),('IMU_WAIT','等待传感器'),
                             ('raw','原始恢复'),('pose','姿态恢复')]:
                if key in e:h.marks.append((e[key]/1e9,text))
        output=io.StringIO()
        with redirect_stdout(output):
            describe(path.name,rows)
        h.report=output.getvalue()
        return h


def panel(c,x,y,w,h):
    c.new_sub_path()
    for a,b,angle in [(x+w-12,y+12,-90),(x+w-12,y+h-12,0),(x+12,y+h-12,90),(x+12,y+12,180)]:
        c.arc(a,b,12,angle*pi/180,(angle+90)*pi/180)
    c.close_path()
    paint(c,'#ffffff');c.fill_preserve()
    paint(c,GRID);c.set_line_width(1);c.stroke()


def line(c,x,y,x2,y2,col=GRID,width=1):
    paint(c,col);c.set_line_width(width)
    c.move_to(x,y);c.line_to(x2,y2);c.stroke()


def render(c,w,h,d,now,live):
    state,q,a=d.at(now)
    att=angles(q) if q else None
    total=max(.01,d.t[-1] if d.t else 0)
    span=15. if live else total
    start=max(0.,now-span) if live else 0.
    top=int(h*.60)
    left=int(w*.46)
    mid=int(w*.72)
    for x,s in ((1,left-7),(left+6,mid-left-12),(mid+6,w-mid-7)):
        panel(c,x,1,s,top-2)
    title(c,21,15,'传感器姿态',16,INK,True)
    label=LABELS.get(state,'等待数据')
    if not live and state=='TRACKING':label='姿态有效'
    title(c,left-141,16,'●  '+label,14,shade(state),True)
    c.save()
    c.rectangle(10,44,left-24,top-80);c.clip()
    if q:
        board(c,q,left*.5,top*.5+3,min(left/5.2,(top-78)/4.25))
    else:
        title(c,left*.5-79,top*.5-18,'等待有效姿态数据',18,MUTED,True)
        title(c,left*.5-83,top*.5+14,'校准或中断期间暂停绘制',14,MUTED)
    c.restore()
    title(c,21,top-32,'MPU6050    /    imu_link',13,MUTED)
    title(c,left-122,top-32,'偏航为相对值',12,MUTED)
    for i,(lab,col) in enumerate(zip(['横滚   ROLL','俯仰   PITCH','相对偏航   YAW'],[GREEN,BLUE,ORANGE])):
        x=left+27;y=top*i/3
        if i:line(c,x,y,mid-26,y)
        title(c,x,y+10,lab,13,col,True)
        title(c,x,y+30,'%+.1f°'%att[i] if att else '—',min(32,int(top/10)),INK,True)
    x=mid+26
    title(c,x,15,'采集概况' if live else '整段记录',16,INK,True)
    rate=(len(d.raw)-1)/(d.raw[-1]-d.raw[0]) if len(d.raw)>1 and d.raw[-1]>d.raw[0] else None
    fields=[('原始消息',str(d.total)),('融合姿态',str(d.fused)),
            ('原始均频','%.2f Hz'%rate if rate else '—'),
            ('当前加速度','%.2f m/s²'%a if a is not None else '—')]
    for i,(key,val) in enumerate(fields):
        y=46+(top-87)*i/4
        title(c,x,y,key,13,MUTED)
        title(c,x+max(86,(w-mid)*.43),y-2,val,15,INK,True)
    line(c,x,top-44,w-20,top-44)
    title(c,x,top-33,'ROS 2   /   '+(('发布中' if d.total else '等待数据') if live else 'MCAP 离线'),13,GREEN,True)
    y=top+12
    panel(c,1,y,w-2,h-y-1)
    title(c,21,y+12,'姿态变化',16,INK,True)
    title(c,132,y+14,'━  横滚',13,GREEN,True)
    title(c,216,y+14,'━  俯仰',13,BLUE,True)
    title(c,w-324,y+14,'●  有效',13,GREEN,True)
    title(c,w-233,y+14,'●  校准 / 确认',13,BLUE,True)
    title(c,w-102,y+14,'●  中断',13,ORANGE,True)
    l,r=60,w-28
    high,low=y+48,h-58
    def px(t):return l+(r-l)*(t-start)/span
    def py(v):return (low+high)/2-(low-high)*v/360
    for v in (-180,0,180):
        line(c,l,py(v),r,py(v))
        title(c,10,py(v)-9,'%d°'%v,11,MUTED)
    for i in range(6):
        t=start+i*span/5
        line(c,px(t),high,px(t),low,'#eff4f7')
        title(c,px(t)-15,h-28,'%.1fs'%t,11,MUTED)
    c.save();c.rectangle(l,high-2,r-l,low-high+4);c.clip()
    for i,col in enumerate((GREEN,BLUE)):
        paint(c,col);c.set_line_width(1.9)
        prev=None
        for t,ang in d.trace:
            if t<start:continue
            val=ang[i]
            if prev is None or t-prev[0]>.3 or abs(prev[1]-val)>180:c.move_to(px(t),py(val))
            else:c.line_to(px(t),py(val))
            prev=(t,val)
        c.stroke()
    c.restore()
    # A stale data source must not leave a green track extending through silence.
    line(c,l,h-41,r,h-41,GRID,7)
    stop=min(now,start+span) if live else total
    res=max(1,min(int(r-l),int(span*80)))
    prev=None
    for j in range(res+1):
        t=start+j*(stop-start)/res
        code=d.at(t)[0]
        col=shade(code)
        if col!=prev:
            if prev:line(c,begin,h-41,px(t),h-41,prev,7)
            prev=col;begin=px(t)
    line(c,begin,h-41,px(stop),h-41,prev,7)
    cursor=px(now)
    line(c,cursor,high-5,cursor,h-34,INK,1.5)
    for i,col in enumerate((GREEN,BLUE)):
        if att:
            paint(c,col);c.arc(cursor,py(att[i]),4,0,2*pi);c.fill()


class Studio:
    def __init__(self):
        self.live=self.playing=self.closing=False
        self.data=History()
        self.path=self.worker=self.rec=None
        self.speed=1
        self.now=0.
        self.bias=None
        self.changing=False
        self.loaded=False
        provider=Gtk.CssProvider()
        provider.load_from_data(CSS)
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(),provider,600)
        win=self.win=Gtk.Window(title='惯性测量工作台  ·  G431')
        win.set_default_size(1136,738)
        win.set_size_request(920,620)
        win.set_position(Gtk.WindowPosition.CENTER)
        win.get_style_context().add_class('station')
        win.connect('delete-event',self.quit)
        win.connect('key-press-event',self.key)
        box=Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        win.add(box)
        head=Gtk.Box(spacing=18)
        head.get_style_context().add_class('mast')
        box.pack_start(head,False,False,0)
        root=Gtk.Box(orientation=Gtk.Orientation.VERTICAL,spacing=9)
        root.set_border_width(15)
        box.pack_start(root,True,True,0)
        def row():
            b=Gtk.Box(spacing=9)
            root.pack_start(b,False,False,0)
            return b
        def label(parent,text,style,grow=False):
            o=Gtk.Label(label=text,xalign=0)
            o.get_style_context().add_class(style)
            if grow:o.set_ellipsize(Pango.EllipsizeMode.END)
            parent.pack_start(o,grow,grow,0)
            return o
        def button(parent,text,cmd,primary=False):
            b=Gtk.Button(label=text)
            if primary:b.get_style_context().add_class('primary')
            b.connect('clicked',lambda *_:cmd())
            parent.pack_start(b,False,False,0)
            return b
        label(head,'惯性测量工作台','brand')
        label(head,'STM32G431    /    CAN    /    RK3588','model',True)
        self.mode=label(head,'离线回放','mode')
        strip=row()
        self.start=button(strip,'开始采集',self.switch,True)
        self.record=button(strip,'录制 20 秒',self.recording)
        self.pick=Gtk.ComboBoxText()
        self.pick.connect('changed',self.select)
        strip.pack_start(self.pick,True,True,0)
        self.refresh_button=button(strip,'刷新',self.refresh)
        self.report=button(strip,'分析报告',self.show_report)
        self.canvas=Gtk.DrawingArea()
        self.canvas.connect('draw',self.draw)
        root.pack_start(self.canvas,True,True,0)
        self.note=label(row(),'','note',True)
        self.scale=Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL,0,1,.001)
        self.scale.set_draw_value(False)
        self.scale.connect('value-changed',self.seek)
        self.scale.connect('button-press-event',lambda *_:self.pause())
        root.pack_start(self.scale,False,False,0)
        bar=row()
        self.play=button(bar,'播放',self.toggle,True)
        self.home=button(bar,'回到开头',lambda:self.jump(0))
        self.next=button(bar,'下一事件',self.jump_next)
        self.rate=button(bar,'1×',self.faster)
        self.tip=label(bar,'空格  播放 / 暂停      Esc  退出','note',True)
        self.clock=label(bar,'','clock')
        self.stats=label(bar,'','note')
        self.sensor=label(strip,'','note',True)
        self.refresh()
        win.show_all()
        self.controls()
        GLib.timeout_add(40,self.tick)

    def controls(self):
        replay=self.loaded and not self.live
        for item in (self.scale,self.play,self.home,self.rate,self.report):
            item.set_sensitive(replay)
        self.next.set_sensitive(replay and bool(self.data.marks))
        for obj in (self.pick,self.refresh_button,self.report,self.scale,self.play,self.home,self.rate,self.next):
            obj.set_visible(not self.live)
        for obj in (self.stats,self.sensor):obj.set_visible(self.live)
        self.pick.set_sensitive(not self.live)
        self.refresh_button.set_sensitive(not self.live)
        self.record.set_sensitive(self.live and self.data.total>0 and self.rec is None)
        self.start.set_label('停止采集' if self.live else '开始采集')
        ctx=self.start.get_style_context()
        if self.live:ctx.add_class('stop')
        else:ctx.remove_class('stop')

    def refresh(self):
        paths=sorted((p.parent for p in BAGS.glob('*/metadata.yaml')),
                     key=lambda p:p.stat().st_mtime,reverse=True)
        self.changing=True
        self.pick.remove_all()
        for p in paths:
            prefix='模拟丢回复' if p.name.startswith('can-demo-') else '实测记录'
            self.pick.append(p.name,prefix+'    /    '+p.name)
        preferred=LATEST.read_text().strip() if LATEST.is_file() else ''
        if not self.pick.set_active_id(preferred) and paths:self.pick.set_active(0)
        self.changing=False
        self.select(self.pick)

    def select(self,pick):
        if self.changing or self.live:return
        self.pause()
        self.loaded=False
        self.data=History()
        self.now=0.
        self.mode.set_text('离线回放')
        self.tip.set_text('空格  播放 / 暂停     Esc  退出')
        self.note.set_text('暂无记录，可先开始采集。')
        self.clock.set_text('—')
        key=pick.get_active_id()
        if key:
            try:
                self.path=BAGS/key
                self.data=History.load(self.path)
                self.scale.set_range(0,max(.01,self.data.t[-1]))
                self.loaded=True
                self.jump(self.data.trace[0][0] if self.data.trace else 0)
            except Exception as exc:self.note.set_text('读取失败  '+str(exc))
        self.controls()
        self.canvas.queue_draw()

    def seek(self,*_):
        if not self.loaded or self.live:return
        self.now=self.scale.get_value()
        self.clock.set_text('%06.2f / %06.2f s'%(self.now,self.data.t[-1]))
        self.canvas.queue_draw()
        if not self.data.trace:
            self.note.set_text('这段记录没有融合姿态。请检查静置校准是否完成。')
        elif self.data.marks:
            self.note.set_text('     ·     '.join('%s  %.3f s'%(txt,t) for t,txt in self.data.marks[:5]))
        else:self.note.set_text('按录包接收时间回放。分析报告包含消息配对和到达间隔统计。')

    def pause(self):
        self.playing=False
        self.play.set_label('播放')
        return False

    def jump(self,t):
        self.pause()
        self.scale.set_value(t)
        self.seek()

    def jump_next(self):
        marks=self.data.marks
        if not marks:return
        t,txt=next(((a,b) for a,b in marks if a>self.now+.00001),marks[0])
        self.jump(t)
        self.tip.set_text('%s   %.4f s'%(txt,t))

    def faster(self):
        self.speed={1:2,2:.5,.5:1}[self.speed]
        self.rate.set_label('%g×'%self.speed)

    def toggle(self):
        if self.live or not self.loaded:return
        if self.playing:self.pause();return
        if self.now>=self.data.t[-1]-.001:self.jump(0)
        self.playing=True
        self.last=time.monotonic()
        self.tip.set_text('空格  暂停     Esc  退出')
        self.play.set_label('暂停')

    def show_report(self):
        dlg=Gtk.Dialog(title='录包分析  /  '+self.path.name,transient_for=self.win,modal=True)
        dlg.set_default_size(688,510)
        area=Gtk.ScrolledWindow()
        view=Gtk.TextView(editable=False,cursor_visible=False,wrap_mode=Gtk.WrapMode.WORD_CHAR)
        view.set_pixels_below_lines(5)
        view.set_border_width(18)
        view.get_buffer().set_text(self.data.report)
        area.add(view)
        dlg.get_content_area().pack_start(area,True,True,0)
        dlg.add_button('关闭',Gtk.ResponseType.CLOSE)
        dlg.show_all()
        dlg.run()
        dlg.destroy()

    def switch(self):
        if self.live:
            self.stop()
            return
        self.pause()
        self.worker=Acquisition()
        self.live=True
        self.bias=None
        self.data=History()
        self.mode.set_text('等待连接')
        self.tip.set_text('等待 CAN 设备')
        self.note.set_text('若系统提示授权，请在板端确认。请将模块静置约 3 秒。')
        self.begin=self.worker.origin
        self.now=0.
        self.scale.set_value(0)
        self.sensor.set_text('MPU6050     /     CAN 500 kbit/s     /     时间轴显示最近 15 秒')
        self.stats.set_text('等待校准')
        self.controls()

    def receive(self):
        for item in self.worker.pull():
            if isinstance(item,Frame):
                self.data.add(item.t,'raw',item.accel)
                if item.q:self.data.add(item.t,'pose',item.q)
                if self.data.total==1:self.controls()
                self.bias=item.bias
                self.note.set_text(item.warning or ('已校准。偏航以本轮启动方向为参考，会随时间漂移。'
                                                     if item.q else '静置校准中，请保持模块静止。'))
            else:
                t,code,detail=item
                self.data.add(t,'state',code)
                self.bias=None
                self.note.set_text(LABELS.get(code,code)+'    '+detail)
            self.data.trim()
        self.stats.set_text(('零偏  X %+.2f   Y %+.2f   Z %+.2f °/s'%tuple(self.bias)) if self.bias else '等待校准')
        if self.worker.skipped:
            self.sensor.set_text('界面队列已跳过 %d 条预览，录制由独立订阅端完成'%self.worker.skipped)
        if not self.worker.thread.is_alive():
            err=self.worker.error
            self.stop()
            self.note.set_text('采集停止  '+err[:95])

    def recording(self):
        if not self.live or self.rec:return
        try:
            self.rec=subprocess.Popen(['bash','run.sh','bag-record','20'],cwd=ROOT,
                                      stdout=subprocess.PIPE,stderr=subprocess.STDOUT,start_new_session=True)
            os.set_blocking(self.rec.stdout.fileno(),False)
        except OSError as exc:
            self.note.set_text(str(exc));return
        self.tail=b''
        self.rec_time=time.monotonic()
        self.tip.set_text('独立录制中 · 停止采集可提前保存')
        self.controls()
        self.record.set_label('录制中')

    def poll_rec(self,finish=False):
        if not self.rec:return
        child=self.rec
        self.tail=(self.tail+(child.stdout.read() or b''))[-4096:]
        if finish and child.poll() is None:
            try:
                child.send_signal(signal.SIGINT)
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                child.terminate()
                child.wait(timeout=2)
        if child.poll() is None:
            self.record.set_label('录制中  %d s'%int(time.monotonic()-self.rec_time))
            return
        self.tail+=child.stdout.read() or b''
        child.stdout.close()
        self.rec=None
        self.record.set_label('录制 20 秒')
        self.tip.set_text('已保存，停止采集后回放' if child.returncode==0 else '未保存，检查存储空间或数据源')
        if child.returncode:print(self.tail.decode(errors='replace'),flush=True)
        self.controls()

    def stop(self):
        self.live=False
        self.poll_rec(True)
        if self.worker:
            self.worker.close()
            self.worker=None
        if not self.closing:self.refresh()

    def tick(self):
        if self.closing:return False
        if self.live:
            self.receive()
            if not self.live:return True
            self.now=time.monotonic()-self.begin
            self.poll_rec()
            self.mode.set_text('实时采集' if self.data.total else '等待连接')
            self.clock.set_text('%06.2f s'%self.now)
            if self.data.total and self.tip.get_text()=='等待 CAN 设备':
                self.tip.set_text('停止采集后切换到离线回放')
            self.canvas.queue_draw()
        elif self.playing:
            t=time.monotonic()
            self.scale.set_value(self.now+(t-self.last)*self.speed)
            self.last=t
            if self.now>=self.data.t[-1]-.001:self.pause()
        return True

    def draw(self,area,c):
        render(c,area.get_allocated_width(),area.get_allocated_height(),self.data,self.now,self.live)

    def key(self,win,event):
        if event.keyval==Gdk.KEY_Escape:win.close()
        elif event.keyval==Gdk.KEY_space and not self.live:self.toggle()
        else:return False
        return True

    def quit(self,*_):
        self.closing=True
        self.stop()
        if Gtk.main_level():Gtk.main_quit()
        return False


if __name__=='__main__':
    os.environ['K8C_STUDIO']='1'
    ui=Studio()
    try:Gtk.main()
    finally:ui.quit()
