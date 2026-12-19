#!/usr/bin/env python3
"""Local GTK viewer for the G431 monitor. Only run.sh touches USB."""
import math
import statistics as stats
import subprocess
import sys
from pathlib import Path

ROOT=Path(__file__).resolve().parent.parent
REPLAY='--replay' in sys.argv
LOG=ROOT/('evidence/imu-gesture.log' if REPLAY else 'logs/imu-watch.log')

def parse(text):
    points=[]
    for line in text.splitlines():
        if not line.startswith(('IMU,','IMU1K,')):
            continue
        try:
            seq,t,*axes=map(int,line.split(',')[1:])
        except ValueError:
            continue
        if (len(axes)!=6 or not 0<=t<2**32 or not 0<=seq<65536
                or any(not -32768<=i<=32767 for i in axes)):
            continue
        if points and (t-points[-1][1])%2**32 not in range(1,2001):
            points=[]
        scale=32.8 if line.startswith('IMU1K,') else 131
        points.append((seq,t,tuple(x/(16384 if i<3 else scale) for i,x in enumerate(axes))))
    return points

def full_scale(points,row,gyro_scale=131):
    """Find both int16 rails in original units, before any display-only correction."""
    scale=gyro_scale if row else 16384
    lo,hi=-32768/scale,32767/scale
    return [(k,i) for k,(_,_,axes) in enumerate(points)
            for i,v in enumerate(axes[3*row:3*row+3]) if v==lo or v==hi]

def baseline(points):
    if len(points)<20:
        return None
    a=[p[2] for p in points[:20]]
    rows=list(zip(*a))
    if not all(.88<=math.hypot(*p[:3])<=1.12 for p in a):
        return None
    if any(max(x)-min(x)>.055 for x in rows[:3]):
        return None
    if any(max(x)-min(x)>1.6 or abs(stats.mean(x))>12 for x in rows[3:]):
        return None
    return [stats.mean(x) for x in rows[3:]]

def test():
    line='IMU,65535,4294967280,0,0,16384,131,-262,0'
    a=parse(line+'\nIMU,0,84,0,0,16384,131,-262,0\nIMU,1,101,0\n')
    assert len(a)==2 and a[1][2]==(0,0,1,1,-2,0)
    assert baseline(a*10)==[1,-2,0] and baseline(a) is None
    assert baseline([(0,0,(0,.4,1,22,0,0))]+a*10) is None
    assert not parse('BOOT A\nIMU,0,1,0,0,40000,0,0,0')
    edges=parse('IMU,0,20,32767,32766,0,-32768,-32767,32767')
    assert full_scale(edges,0)==[(0,0)] and full_scale(edges,1)==[(0,0),(0,2)]
    assert not full_scale(a,1)
    w=parse('IMU1K,1,30,0,0,16384,328,0,32767')
    assert w[0][2][3]==10 and full_scale(w,1,32.8)==[(0,2)]
    print('PASS signed full-scale markers, adjacent raw values excluded')
    print('PASS IMU plot parser, signed units, tick wrap, static window, movement rejection')

if __name__=='__main__' and '--test' in sys.argv:
    test()
    sys.exit(0)

import gi
gi.require_version('Gtk','3.0')
gi.require_version('PangoCairo','1.0')
from gi.repository import Gtk, GLib, Gdk, Pango, PangoCairo

COLORS=('#008575','#3461c3','#cb5b24')
CSS=b"""
window {background:#f1f5f8;color:#19334c;font-family:"Noto Sans CJK SC",sans-serif;}
.title {font-size:22px;font-weight:700;color:#10293f;}
.sub {font-size:14px;color:#435c73;}
.tag {background:#dcefe9;color:#0a6559;padding:6px 14px;border-radius:12px;font-weight:700;}
button.go {background:#0a695f;border:0;box-shadow:none;text-shadow:none;color:white;border-radius:8px;padding:8px 20px;font-weight:bold;}
button.go:disabled {background:#b7c6c9;color:#3e5259;}
"""

def paint(ctx,color):
    ctx.set_source_rgb(*(int(color[n:n+2],16)/255 for n in (1,3,5)))

def title(ctx,x,y,s,size=12,color='#395167',bold=False):
    p=PangoCairo.create_layout(ctx)
    f=Pango.FontDescription('Noto Sans CJK SC')
    f.set_absolute_size(size*Pango.SCALE)
    if bold: f.set_weight(Pango.Weight.BOLD)
    p.set_font_description(f)
    p.set_text(s,-1)
    paint(ctx,color)
    ctx.move_to(x,y)
    PangoCairo.show_layout(ctx,p)

class View:
    def __init__(self):
        provider=Gtk.CssProvider()
        provider.load_from_data(CSS)
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(),provider,
            Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        self.points=[]; self.bias=None; self.key=None; self.child=None
        self.done=True
        self.win=Gtk.Window(title='MPU6050 · 六轴观测 | K8C')
        self.win.set_default_size(920,620)
        self.win.set_size_request(820,560)
        self.win.set_position(Gtk.WindowPosition.CENTER)
        self.win.connect('destroy',Gtk.main_quit)
        self.win.connect('key-press-event',self.keypress)
        box=Gtk.Box(orientation=Gtk.Orientation.VERTICAL,spacing=12)
        self.win.add(box)
        box.set_border_width(22)
        def add(row,w,grow=False,style=''):
            if style: w.get_style_context().add_class(style)
            row.pack_start(w,grow,grow,0)
            return w
        top=add(box,Gtk.Box(spacing=14))
        add(top,Gtk.Label(label='六轴运动观测',xalign=0),False,'title')
        add(top,Gtk.Label(label='MPU6050    /    G431    /    CAN    /    K8C',xalign=0),True,'sub')
        self.tag=add(top,Gtk.Label(label='等待采集'),False,'tag')
        self.help=add(box,Gtk.Label(xalign=0),False,'sub')
        self.help.set_text('先静放 2 秒，再慢慢倾斜，停住后观察两张图的区别。')
        self.area=add(box,Gtk.DrawingArea(),True)
        self.area.connect('draw',self.draw)
        self.state=add(box,Gtk.Label(xalign=0),False,'sub')
        bottom=add(box,Gtk.Box(spacing=15))
        self.chk=add(bottom,Gtk.CheckButton(label='扣除前 2 秒估计的陀螺零偏'))
        self.chk.set_sensitive(False)
        self.chk.connect('toggled',lambda *_:self.area.queue_draw())
        add(bottom,Gtk.Label(label='仅改变显示，保留原始记录',xalign=0),True,'sub')
        self.go=add(bottom,Gtk.Button(label='采集 20 秒'),False,'go')
        if REPLAY:
            self.go.set_label('关闭回放')
            self.go.connect('clicked',lambda *_:self.win.close())
        else:
            self.go.connect('clicked',self.start)
        self.win.show_all()
        self.win.present()
        self.refresh()
        if not REPLAY: GLib.timeout_add(100,self.refresh)

    def keypress(self,win,event):
        if event.keyval==Gdk.KEY_Escape:
            win.close()
        return False

    def start(self,*_):
        if REPLAY or self.child or not self.go.get_sensitive(): return
        self.help.set_text('若终端提示 sudo，请在终端输入板端密码。开始后先静置 2 秒，再慢慢倾斜。')
        self.child=subprocess.Popen(['bash','run.sh','imu-watch'],cwd=ROOT,
                                    stdout=subprocess.DEVNULL)
        self.go.set_sensitive(False)

    def refresh(self):
        if self.child and self.child.poll() is not None:
            if self.child.returncode:
                self.help.set_text('采集未完成。请在启动终端核对密码提示，检查 CAN 是否被其他程序占用。')
            self.child=None
            self.go.set_sensitive(True)
        try:
            stat=LOG.stat()
            key=(stat.st_mtime_ns,stat.st_size)
            if self.key==key:
                if not self.done and GLib.get_monotonic_time()-self.changed>1800000:
                    self.tag.set_text('记录已停止')
                    self.go.set_sensitive(not self.child)
                return True
            self.key=key
            self.changed=GLib.get_monotonic_time()
            data=LOG.read_text(encoding='utf8',errors='replace')
        except FileNotFoundError:
            self.state.set_text('找不到 evidence/imu-gesture.log' if REPLAY else
                                '点击下方按钮开始。每轮 20 秒，结束后保留本轮曲线。')
            return True
        p=parse(data)
        if not p or len(p)<len(self.points):
            self.chk.set_active(False)
        self.gyro_scale=32.8 if "IMU1K," in data else 131
        self.points=p
        self.bias=baseline(p)
        self.chk.set_sensitive(self.bias is not None)
        self.done='观察 200 组' in data or 'error:' in data
        self.go.set_sensitive(not self.child and self.done)
        if 'error:' in data:
            self.tag.set_text('采集中断')
            self.state.set_text(data.split('error:')[-1].splitlines()[0][:64])
        elif p:
            self.tag.set_text('本轮完成' if self.done else '采集中   %d / 200'%len(p))
            dt=(p[-1][1]-p[0][1])%2**32
            rate=1000*((p[-1][0]-p[0][0])%65536)/dt if dt else 0
            status='节点 %.1f Hz   ·   画面抽取 10 Hz   ·   样本 #%d   ·   '%(rate,p[-1][0])
            if self.bias:
                status+='零偏估计 %+.2f   %+.2f   %+.2f °/s'%tuple(self.bias)
            elif len(p)<20:
                status+='等待静置样本'
            else:
                status+='初始读数波动较大，保留原值'
            self.state.set_text(status)
            self.help.set_text('先静放 2 秒，再慢慢倾斜。停住时观察重力在三个轴上的分量与角速度。')
        else:
            self.tag.set_text('读取中')
        if REPLAY:
            self.go.set_sensitive(True)
            if not self.done or len(p)!=200 or 'error:' in data:
                self.tag.set_text('回放数据不完整')
            else:
                self.tag.set_text('实测回放  ·  200 组')
            self.help.set_text('2026-12-15  倾斜实验    /    红圈标出原始读数达到量程边界的位置。本次回放不访问 CAN。')
        self.area.queue_draw()
        return True

    def draw(self,area,ctx):
        width,height=area.get_allocated_width(),area.get_allocated_height()
        h=(height-12)/2
        a=[row[2] for row in self.points]
        dt=[(row[1]-self.points[0][1])%2**32/1000 for row in self.points]
        for row in (0,1):
            top=(h+12)*row
            paint(ctx,'#ffffff')
            ctx.rectangle(0,top,width,h)
            ctx.fill()
            title(ctx,18,top+12,('加速度   /   g','角速度   /   °/s')[row],17,'#19334c',True)
            data=[s[3*row:3*row+3] for s in a]
            hits=full_scale(self.points,row,getattr(self,'gyro_scale',131))
            if hits:
                axes=''.join('XYZ'[i] for i in sorted({i for _,i in hits}))
                title(ctx,295,top+14,'%s 满量程 %d 点'%(axes,len(hits)),13,'#b01f38',True)
            if row and self.bias and self.chk.get_active():
                data=[tuple(x-y for x,y in zip(s,self.bias)) for s in data]
                title(ctx,175,top+15,'已扣零偏',13,'#008575')
            if a and not row:
                title(ctx,175,top+15,'合量  %.3f g'%math.hypot(*a[-1][:3]),13)
            high=max((abs(x) for v in data for x in v),default=0)
            scales=(10,25,50,100,150,250,300,500,750,1000,1050) if row else (1.2,1.5,2,2.5)
            lim=next((v for v in scales if v>=high),scales[-1])
            x0,x1=56,width-30
            mid=top+h/2+10; d=h/2-42
            for tick in (1,0,-1):
                y=mid-tick*d
                color='#a7bbc9' if tick==0 else '#e2eaf1'
                paint(ctx,color)
                ctx.set_line_width(1)
                ctx.move_to(x0,y);ctx.line_to(x1,y);ctx.stroke()
                title(ctx,14,y-9,'%g'%(lim*tick),12,'#627487')
            span=max(20,math.ceil(dt[-1]/5)*5) if dt else 20
            for t in range(0,span+1,5):
                x=x0+(x1-x0)*t/span
                paint(ctx,'#e2eaf1');ctx.move_to(x,mid-d);ctx.line_to(x,mid+d);ctx.stroke()
                title(ctx,x-9,mid+d+4,'%d s'%t,12,'#627487')
            for i,c in enumerate(COLORS):
                label='XYZ'[i]+'   '+('%+.2f'%data[-1][i] if data else '—')
                title(ctx,width-345+112*i,top+13,label,15,c,True)
                if not data: continue
                paint(ctx,c);ctx.set_line_width(2.2)
                for k,s in enumerate(data):
                    x=x0+(x1-x0)*dt[k]/span
                    y=mid-s[i]*d/lim
                    if not k or dt[k]-dt[k-1]>.25: ctx.move_to(x,y)
                    else: ctx.line_to(x,y)
                ctx.stroke()
                ctx.arc(x,y,3.2,0,math.tau);ctx.fill()
            for k,i in hits:
                x=x0+(x1-x0)*dt[k]/span
                y=mid-data[k][i]*d/lim
                ctx.arc(x,y,4.2,0,math.tau)
                paint(ctx,'#ffffff');ctx.fill_preserve()
                paint(ctx,'#b01f38');ctx.set_line_width(2.2);ctx.stroke()

if __name__=='__main__':
    view=View()
    Gtk.main()
