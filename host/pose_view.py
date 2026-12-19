#!/usr/bin/env python3
"""Live GTK + ROS 2 with a bounded history, or timestamped offline replay."""
import sys
from pose_stream import Stream
import time
from pose import GESTURE, angles, Pose, samples
from imu_view import Gtk, Gdk, GLib, CSS, paint, title
from pose_drawing import board, chart, COLORS

REPLAY='--replay' in sys.argv
FAULT_TEST='pose-recovery-test' in sys.argv
CAN_TEST='can-recovery-test' in sys.argv


class App:
    def __init__(self):
        provider=Gtk.CssProvider()
        provider.load_from_data(CSS)
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(),provider,
                                                Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        self.win=Gtk.Window(title='姿态实验室  |  MPU6050  ·  G431  ·  K8C')
        self.win.set_default_size(960,670)
        self.win.set_size_request(820,610)
        self.win.set_position(Gtk.WindowPosition.CENTER)
        self.win.connect('destroy',Gtk.main_quit)
        self.win.connect('key-press-event',self.key)
        frame=Gtk.Box(orientation=Gtk.Orientation.VERTICAL,spacing=10)
        self.win.add(frame)
        frame.set_border_width(20)
        top=Gtk.Box(spacing=14)
        frame.pack_start(top,False,False,0)
        self.label(top,'CAN 掉线实验' if CAN_TEST else '掉线模拟实验' if FAULT_TEST else '姿态实验室','title')
        self.label(top,'MPU6050    /    G431    /    CAN    /    K8C','sub',True)
        self.status=self.label(top,'准备中','tag')
        self.hint=self.label(frame,'','sub')
        self.canvas=Gtk.DrawingArea()
        self.canvas.connect('draw',self.draw)
        frame.pack_start(self.canvas,True,True,0)
        bottom=Gtk.Box(spacing=15)
        frame.pack_start(bottom,False,False,0)
        self.info=self.label(bottom,'','sub',True)
        self.btn=Gtk.Button(label='重新播放' if REPLAY else '开始连续采集')
        self.btn.get_style_context().add_class('go')
        self.btn.connect('clicked',self.start)
        bottom.pack_end(self.btn,False,False,0)
        self.child=None
        self.active=False
        self.bridge=None
        self.changed=0.
        self.ros_note=""
        self.reset()
        self.win.show_all()
        if REPLAY:
            self.start()
        else:
            self.hint.set_text('把模块放稳，点右下角采集。前 3 秒保持静止，随后慢慢倾斜再停住。')
            self.info.set_text('若提示 sudo，请在启动终端输入密码。')
            if FAULT_TEST or CAN_TEST or 'pose-auto' in sys.argv:
                GLib.idle_add(self.start)
        self.win.connect('delete-event',self.shutdown)
        GLib.timeout_add(30,self.update)

    def shutdown(self,*_):
        if self.child:
            self.stop()
        return False

    def stop(self):
        if self.child:
            self.child.close()
            self.child=None
        if self.bridge:
            self.bridge.close()
            self.bridge=None
        self.active=False
        self.btn.set_label('开始连续采集')
        self.btn.set_sensitive(True)
        self.status.set_text('已停止')
        self.hint.set_text('保留最后姿态。重新开始会再次估计零偏。')

    def label(self,parent,text,style,grow=False):
        item=Gtk.Label(label=text,xalign=0)
        item.get_style_context().add_class(style)
        parent.pack_start(item,grow,grow,0)
        return item

    def reset(self):
        self.p=Pose(1.2 if REPLAY else 2.)
        self.history=[]
        self.n=0
        self.paused=False
        self.recovered=0
        self.status.set_text('实测回放' if REPLAY else '等待采集')
        self.canvas.queue_draw()

    def key(self,win,event):
        if event.keyval==Gdk.KEY_Escape:
            win.close()
        return False

    def start(self,*_):
        if self.child:
            self.stop()
            return
        if self.active:
            return
        self.reset()
        self.btn.set_sensitive(False)
        self.hint.set_text('历史记录回放，前 1.2 秒估计零偏。观察模块转动与两条曲线。' if REPLAY else
                           '保持静止，等待校准。若启动终端提示 sudo，请在终端输入密码。')
        self.info.set_text('准备采样')
        if REPLAY:
            try:
                self.rows=samples(GESTURE)
                if not self.rows: raise ValueError('回放为空')
            except (ValueError,OSError) as e:
                self.end(str(e));return
            self.start_time=time.monotonic()
            self.active=True
        else:
            try:
                from imu_ros import Bridge
                self.bridge=Bridge()
                self.ros_note='ROS 2'
            except Exception as exc:
                print('ROS 2:',exc,flush=True)
                self.ros_note='ROS 2 未启动'
                self.bridge=None
            self.child=Stream(FAULT_TEST,CAN_TEST)
            self.active=True
            self.btn.set_sensitive(True)
            self.btn.set_label('停止采集')
            self.status.set_text('等待数据')
            self.changed=time.monotonic()
        return False

    def end(self,error=''):
        self.active=False
        self.btn.set_sensitive(self.child is None)
        if not error and self.p.preview and not self.p.q:
            self.status.set_text('仅倾角预览')
            self.hint.set_text('未完成校准，未计算偏航。')
        elif error or not self.p.q:
            error=error or '没有有效倾角，请放稳后重新采集。'
            self.status.set_text('采集未通过')
            self.hint.set_text(error[:66])
        else:
            self.status.set_text('回放结束' if REPLAY else '本轮完成')
            self.hint.set_text('满量程处的真实转速未知，之后的角度可能有误差。' if self.p.hits else
                               '本轮已结束，保留最后姿态。偏航仅作相对参考，绕竖直方向会漂移。')
        self.canvas.queue_draw()

    def sensor_event(self):
        stream=self.child
        self.paused=True
        if self.p.count:
            self.p.invalidate()
            self.history=[]
        if stream.event in ('CAN_RETRY','CAN_WAIT'):
            self.status.set_text('CAN 回复超时' if stream.event=='CAN_RETRY' else 'CAN 通信中断')
            self.hint.set_text(('主机模拟丢包，请保持静止，无需拔线。' if CAN_TEST else
                                '正在自动重试，请检查节点供电和 CAN 连接。')+'  '+stream.detail[:3])
        elif stream.event=='IMU_WAIT':
            self.status.set_text('传感器等待恢复')
            self.hint.set_text('主机模拟无应答 3 秒，请保持静止，无需拔线。' if FAULT_TEST and 'code=2 ' in stream.detail else stream.detail[:70])
        elif stream.event in ('IMU_VERIFY','CAN_VERIFY'):
            self.status.set_text('CAN 恢复确认中' if stream.event=='CAN_VERIFY' else '恢复确认中')
            self.hint.set_text('已收到新样本  '+stream.detail+'，请保持静止。')
        else:
            self.status.set_text('恢复采集')
            self.recovered=stream.recoveries
            self.hint.set_text('请静放 3 秒，重新估计零偏。')
        self.info.set_text('数据暂停  ·  等待连续 3 组有效数据  ·  暂停 %d 次'%stream.outages)
        self.canvas.queue_draw()

    def consume(self,r):
        self.paused=False
        self.n+=1
        if self.p.add(r):
            if self.p.t == self.p.ready_at:
                self.history=[]
            if not self.history or self.history[-1][0]<self.p.t:
                self.history.append((self.p.t,self.p.att))
            else:
                self.history=[(self.p.t,self.p.att)]
            self.status.set_text('实测回放' if REPLAY else '实时跟随')
            self.info.set_text('零偏   X %+.2f    Y %+.2f    Z %+.2f  °/s      ·      满量程 %d 组'%(*self.p.bias,self.p.hits))
            text='历史倾斜记录   /   10 Hz 抽读   /   角度由原始数据重新解算' if REPLAY else '校准完成，慢慢倾斜再停住。图中蓝色板面和三个坐标轴随姿态旋转。'
            self.hint.set_text(self.p.warning+'    ·    '+text if self.p.warning else text)
        else:
            if self.p.count==1:
                self.history=[]
            if self.p.preview:
                self.history.append((self.p.t,angles(self.p.preview)))
            self.status.set_text('倾角预览' if self.p.preview else '等待静置')
            self.info.set_text('未校准    ·    满量程 %d 组    ·    暂不显示偏航'%self.p.hits)
            self.hint.set_text('先放稳 3 秒，等「实时跟随」再移动。当前仅用加速度估计倾角，晃动时会有偏差。')
        self.canvas.queue_draw()

    def ros_error(self,exc):
        print('ROS 2:',exc,flush=True)
        self.bridge.close()
        self.bridge=None
        self.ros_note='ROS 2 已断开'

    def update(self):
        if REPLAY:
            if self.active:
                now=time.monotonic()-self.start_time
                while self.n<len(self.rows) and ((self.rows[self.n][1]-self.rows[0][1])&0xffffffff)<=now*1000:
                    self.consume(self.rows[self.n])
                if self.n==len(self.rows):
                    self.end()
            return True
        if self.child:
            try:
                for r in self.child.read():
                    self.changed=time.monotonic()
                    if r is None:
                        self.sensor_event()
                        if self.bridge:
                            try:
                                self.bridge.event(self.child.event,self.child.detail)
                            except Exception as exc:
                                self.ros_error(exc)
                        continue
                    self.consume(r)
                    if self.recovered:
                        if not self.p.q:
                            self.hint.set_text('采集已恢复，请静放约 3 秒重新校准。相对偏航从本轮重新计算。')
                        self.info.set_text(self.info.get_text()+'    ·    恢复 %d 次'%self.recovered)
                    if self.bridge:
                        try:
                            self.bridge.send(self.p)
                        except Exception as exc:
                            self.ros_error(exc)
                    self.status.set_text(self.status.get_text()+'  ·  '+self.ros_note)
                    self.history=self.history[-700:]
                if (self.n or self.paused) and time.monotonic()-self.changed>3.0:
                    raise RuntimeError('数据流已暂停，请检查 CAN 和终端。')
            except (ValueError,RuntimeError,OSError) as exc:
                self.stop()
                self.end(str(exc))
        return True

    def draw(self,area,c):
        w,h=area.get_allocated_width(),area.get_allocated_height()
        sw=w-310
        sh=h-190
        paint(c,'#fffFFF');c.paint()
        paint(c,'#f4f8fb');c.rectangle(sw,0,310,sh);c.fill()
        c.save()
        c.rectangle(0,0,sw,sh);c.clip()
        orient=self.p.q or self.p.preview
        shown=self.p.att if self.p.q else (angles(orient) if orient else None)
        if self.paused:
            title(c,sw*.5-100,sh*.48,'暂无有效数据，暂停显示',17,'#a04a24',True)
        else:
            board(c,orient or (1,0,0,0),sw*.5,sh*.52,min(sw/5.8,sh/4.65))
        c.restore()
        title(c,20,12,'采集暂停' if self.paused else '模块姿态' if self.p.q else ('粗略倾角  ·  未校准' if orient else '等待校准  ·  示意姿态'),15,'#1d364d',True)
        title(c,sw-205,13,'%5.2f s    /    %d 组'%(self.p.t,self.n),13)
        for i,(name,color) in enumerate(zip(('横滚   ROLL','俯仰   PITCH','相对偏航   YAW'),COLORS)):
            y=sh*(.08+i*.246)
            title(c,sw+23,y,name,14,color,True)
            title(c,sw+23,y+22,('%+.1f°'%shown[i]) if shown and (i<2 or self.p.q) else '—',28,'#16334d',True)
        title(c,sw+23,sh-53,'加速度  —' if self.paused else '加速度  %.3f g     ·     无绝对航向'%self.p.raw_norm,14)
        title(c,16,sh+5,'倾角变化',16,'#16334d',True)
        title(c,117,sh+7,'━  横滚',14,COLORS[0],True)
        title(c,202,sh+7,'━  俯仰',14,COLORS[1],True)
        title(c,w-232,sh+8,('±%d °/s    ·    最近 30 秒'%(self.p.range_dps or 1000)) if not REPLAY else '历史回放   /   节点时间',13)
        c.set_line_width(1)
        chart(c,w,h,self.history,20 if REPLAY else 30)


if __name__=='__main__':
    app=App()
    try:
        Gtk.main()
    finally:
        app.shutdown()
