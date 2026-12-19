"""ROS 2 Jazzy publisher, standalone stream and independent DDS test subscriber."""
import math
import sys
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import String

RAW = '/imu/data_raw'
FUSED = '/imu/data'
STATE = '/imu/state'


def message(p, stamp, fused):
    msg = Imu()
    msg.header.frame_id = 'imu_link'
    msg.header.stamp = stamp
    a = msg.linear_acceleration
    a.x, a.y, a.z = (x*9.80665 for x in p.accel)
    w = msg.angular_velocity
    bias = p.bias if fused else (0.,0.,0.)
    w.x,w.y,w.z = (math.radians(g-b) for g,b in zip(p.gyro,bias))
    if fused:
        o=msg.orientation
        o.w,o.x,o.y,o.z = p.q
    else:
        msg.orientation_covariance[0]=-1.
    return msg


class Bridge:
    def __init__(self):
        rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
        try:
            self.node=rclpy.create_node('g431_imu')
            self.raw=self.node.create_publisher(Imu,RAW,qos)
            self.fused=self.node.create_publisher(Imu,FUSED,qos)
            self.state=self.node.create_publisher(String,STATE,10)
            self.last_state=None
        except Exception:
            rclpy.try_shutdown()
            raise
        self.last_restart=None

    def event(self,code,detail=''):
        text=code+(','+detail if detail else '')
        if text!=self.last_state:
            self.state.publish(String(data=text))
            self.last_state=text

    def send(self,p):
        # Tie MCU elapsed time to the first host reception. Never use the
        # uncorrected wall clock to calculate the integration period.
        now=self.node.get_clock().now().nanoseconds
        age=round(p.t*1e9)
        if self.last_restart!=p.restarts or abs(now-(self.origin+age))>500_000_000:
            self.origin=now-age
            self.last_restart=p.restarts
        ns=min(now,self.origin+age)
        stamp=rclpy.time.Time(nanoseconds=ns).to_msg()
        self.event('TRACKING' if p.q else 'CALIBRATING')
        self.raw.publish(message(p,stamp,False))
        if p.q:
            self.fused.publish(message(p,stamp,True))
        rclpy.spin_once(self.node,timeout_sec=0.)

    def close(self):
        self.node.destroy_node()
        rclpy.try_shutdown()


def listen():
    rclpy.init(args=[])
    node=rclpy.create_node('k8c_imu_check')
    stamps={RAW:[], FUSED:[]}
    def accept(name,msg):
        s=msg.header.stamp
        ns=s.sec*10**9+s.nanosec
        v=msg.angular_velocity
        a=msg.linear_acceleration
        assert msg.header.frame_id=='imu_link' and ns>0
        assert all(math.isfinite(t) for t in (v.x,v.y,v.z,a.x,a.y,a.z))
        assert max(map(abs,(v.x,v.y,v.z)))<19 and max(map(abs,(a.x,a.y,a.z)))<20
        if name==RAW:
            assert msg.orientation_covariance[0]==-1
        else:
            o=msg.orientation
            assert abs(math.hypot(o.w,o.x,o.y,o.z)-1)<1e-6
        if stamps[name]:
            assert ns>stamps[name][-1]
        else:
            print(name,msg.header.frame_id,'|a| %.4f m/s²'%math.hypot(a.x,a.y,a.z),
                  'gyro(rad/s)',[round(x,5) for x in (v.x,v.y,v.z)],flush=True)
        stamps[name].append(ns)
    try:
        for name in stamps:
            node.create_subscription(Imu,name,lambda msg,key=name:accept(key,msg),qos)
        stop=time.monotonic()+12
        while len(stamps[FUSED])<50 and time.monotonic()<stop:
            rclpy.spin_once(node,timeout_sec=.2)
        paired=set(stamps[RAW]).intersection(stamps[FUSED])
        print('received raw=%d fused=%d paired=%d'%(len(stamps[RAW]),len(stamps[FUSED]),len(paired)))
        if len(paired)<45:
            raise SystemExit('请先启动连续采集，静放 3 秒并确认两个话题均在发布。')
        dt=(max(paired)-min(paired))/1e9
        print('PASS independent subscriber: monotonic time, frame, finite SI data, quaternion norm, %.2f Hz'%((len(paired)-1)/dt))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def publish():
    from pose_stream import Stream
    from pose import Pose
    p=Pose()
    bridge=Bridge()
    stream=None
    try:
        stream=Stream()
        print('静置 3 秒后观察 /imu/data，Ctrl+C 停止。',flush=True)
        while True:
            for row in stream.read():
                if row is None:
                    bridge.event(stream.event,stream.detail)
                    if p.count:
                        p.invalidate()
                    continue
                p.add(row)
                bridge.send(p)
                if p.count%100==0:
                    print(p.count,p.range_dps,'dps',p.att if p.q else '请保持静止',flush=True)
            time.sleep(.005)
    except KeyboardInterrupt:
        pass
    finally:
        if stream:
            stream.close()
        bridge.close()


if __name__=='__main__':
    (listen if sys.argv[1]=='ros-test' else publish)()
