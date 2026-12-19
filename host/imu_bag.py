"""Bounded IMU sessions. Record local DDS traffic, inspect and replay MCAP."""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import uuid

import rosbag2_py as bag
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.signals import SignalHandlerOptions
from imu_ros import RAW, FUSED, STATE, Bridge, Imu, String, qos, rclpy
from pose import ROOT, Pose

TYPES={RAW:Imu,FUSED:Imu,STATE:String}
BAGS=ROOT/'bags'
LATEST=BAGS/'last.txt'
REMAP={t:'/replay'+t for t in TYPES}
OPTIONS=bag.ConverterOptions('cdr','cdr')

def storage(path):
    return bag.StorageOptions(uri=str(path),storage_id='mcap')

def choose(arg):
    if not arg and not LATEST.is_file():
        raise SystemExit('暂无记录。先运行 bash run.sh bag-demo 或 bag-record。')
    path=Path(arg) if arg else BAGS/LATEST.read_text().strip()
    if not (path/'metadata.yaml').is_file():
        raise SystemExit('找不到记录目录中的 metadata.yaml')
    return path.resolve()

def record(seconds,demo):
    if not 1<=seconds<=300:
        raise SystemExit('单次录制时长为 1 至 300 秒。')
    BAGS.mkdir(exist_ok=True)
    if shutil.disk_usage(BAGS).free<256*1024**2:
        raise SystemExit('剩余空间低于 256 MiB，未录制。')
    os.umask(0o077)
    name=('can-demo-' if demo else 'imu-')+uuid.uuid4().hex[:12]
    path=BAGS/name
    writer=bag.SequentialWriter()
    writer.open(storage(path),OPTIONS)
    counts=dict.fromkeys(TYPES,0)
    start=None
    last_imu={RAW:None,FUSED:None}
    finish_pair=None
    wall=time.time_ns()
    origin=time.monotonic_ns()
    def save(topic,msg):
        nonlocal start,finish_pair
        now=time.monotonic_ns()
        if finish_pair is not None:
            # After the time limit admit only the counterpart of the last
            # IMU sample. Never manufacture a pose or admit another sample.
            if topic!=finish_pair[0] or stamp(msg)!=finish_pair[1]:
                return
            finish_pair=None
        if topic in last_imu:
            last_imu[topic]=stamp(msg)
        if start is None:
            start=now
            print('已收到数据，录制 %d 秒。Ctrl+C 提前保存。'%seconds)
        if topic==STATE:
            print('%6.2fs '%((now-start)/1e9)+msg.data)
        writer.write(topic,serialize_message(msg),wall+now-origin)
        counts[topic]+=1
    node=bridge=stream=None
    try:
        if demo:
            from pose_stream import Stream
            bridge=Bridge()
            pose=Pose()
        else:
            rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
        node=rclpy.create_node('g431_bag_recorder')
        for i,(topic,cls) in enumerate(TYPES.items(),1):
            kind='std_msgs/msg/String' if cls is String else 'sensor_msgs/msg/Imu'
            writer.create_topic(bag.TopicMetadata(id=i,name=topic,type=kind,serialization_format='cdr'))
            node.create_subscription(cls,topic,lambda m,key=topic:save(key,m),
                                     10 if cls is String else qos)
        print('目录',path)
        if demo:
            print('真实采集，主机模拟 CAN 丢回复。请保持静置。')
            stream=Stream(can_test=True)
        else:
            print('等待本机 IMU 话题，请在另一终端启动 pose-auto 或 ros-imu。')
        deadline=time.monotonic()+60
        while True:
            if stream:
                for row in stream.read():
                    if row is None:
                        bridge.event(stream.event,stream.detail)
                        if pose.count: pose.invalidate()
                    else:
                        pose.add(row)
                        bridge.send(pose)
            rclpy.spin_once(node,timeout_sec=.005 if demo else .05)
            if start is not None and time.monotonic_ns()-start>=seconds*10**9:
                # spin_once dispatches just one subscription. At a raw/fused
                # boundary allow up to 30 ms to drain the same header stamp.
                a,b=last_imu[RAW],last_imu[FUSED]
                if a!=b:
                    finish_pair=(RAW,b) if a is None or (b is not None and b>a) else (FUSED,a)
                    until=time.monotonic()+.030
                    while finish_pair is not None:
                        remain=until-time.monotonic()
                        if remain<=0:break
                        rclpy.spin_once(node,timeout_sec=remain)
                break
            if start is None and time.monotonic()>deadline:
                break
    except KeyboardInterrupt:
        print('正在保存。')
    finally:
        writer.close()
        if stream: stream.close()
        if node: node.destroy_node()
        if bridge: bridge.close()
        elif rclpy.ok(): rclpy.try_shutdown()
    if not counts[RAW]:
        raise SystemExit('未录到原始数据，保留之前的默认回放。')
    tmp=BAGS/(name+'.tmp')
    tmp.write_text(name+'\n')
    tmp.replace(LATEST)
    print('已保存',counts)
    return path

def read(path):
    reader=bag.SequentialReader()
    reader.open(storage(path),OPTIONS)
    while reader.has_next():
        topic,data,ns=reader.read_next()
        if topic in TYPES:
            yield topic,deserialize_message(data,TYPES[topic]),ns

def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nanosec

def info(path):
    print('MCAP',path)
    frames={RAW:[],FUSED:[]}
    t0=None
    events=0
    for topic,msg,t in read(path):
        if t0 is None: t0=t
        if topic==STATE:
            events+=1
            print('%6.2fs '%((t-t0)/1e9)+msg.data)
        else:
            frames[topic].append(stamp(msg))
    for key,values in frames.items():
        delta=[(b-a)*1e-9 for a,b in zip(values,values[1:])]
        print('%s  %d 条  最大采样间隔 %.3f s  非递增 %d'%(
            key,len(values),max(delta,default=0),sum(x<=0 for x in delta)))
    if not frames[FUSED]:
        print('本轮没有融合姿态。请检查静置校准是否完成、是否有通信中断。')
    print('状态 %d 条，时间戳配对 %d 组'%(events,len(set(frames[RAW])&set(frames[FUSED]))))

def play_args(path):
    return ['ros2','bag','play',str(path),'--disable-keyboard-controls','--delay','1',
            '--topics',*TYPES,'--remap',*[k+':='+v for k,v in REMAP.items()]]

def digest(m):
    return hashlib.sha256(serialize_message(m)).digest()

def check(path):
    # Only replay-scoped subscriptions. Compare ordered payloads, including stamps.
    expect={k:[] for k in TYPES}
    seen={k:[] for k in TYPES}
    t0=None
    for k,msg,ns in read(path):
        if t0 is None: t0=ns
        expect[k].append(digest(msg))
    if not expect[RAW]: raise SystemExit('没有有效 IMU 记录。')
    rclpy.init(args=[])
    node=rclpy.create_node('g431_replay_check')
    proc=None
    try:
        for topic,cls in TYPES.items():
            node.create_subscription(cls,REMAP[topic],lambda m,key=topic:seen[key].append(digest(m)),qos)
        proc=subprocess.Popen(play_args(path))
        deadline=time.monotonic()+(ns-t0)/1e9+12
        done=None
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.02)
            if proc.poll() is not None:
                if done is None: done=time.monotonic()
                if seen==expect or time.monotonic()-done>1: break
        for k in TYPES:
            print('%s %d/%d %s'%(REMAP[k],len(seen[k]),len(expect[k]),
                                'MATCH' if seen[k]==expect[k] else 'DIFFERENT'))
        if proc.poll()!=0 or seen!=expect:
            raise SystemExit('回放消息不一致或超时')
        print('PASS replay via ROS 2 DDS, ordered payloads and original timestamps')
    finally:
        if proc and proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()

def main():
    mode=sys.argv[1]
    arg=sys.argv[2] if len(sys.argv)>2 else None
    if len(sys.argv)>3: raise SystemExit('只接受一个时长或路径参数。')
    if mode in ('bag-record','bag-demo'):
        if arg and not arg.isdecimal(): raise SystemExit('时长使用整数秒。')
        demo=mode=='bag-demo'
        if arg and demo: raise SystemExit('bag-demo 固定录制 14 秒。')
        return info(record(14 if demo else int(arg or 20),demo))
    path=choose(arg)
    if mode=='bag-info': info(path)
    elif mode=='bag-play': os.execvp('ros2',play_args(path))
    elif mode=='bag-check': check(path)
    elif mode=='bag-report':
        from bag_report import describe
        def rows():
            for key,m,ns in read(path):
                if key==STATE:
                    yield m.data.split(',',1)[0],ns,None
                else:
                    yield ('RAW' if key==RAW else 'FUSED'),ns,stamp(m)
        try:
            describe(path.name,rows())
        except ValueError as exc:
            raise SystemExit(str(exc)) from exc
    elif mode=='bag-view':
        from bag_view import show
        show(path.name,read(path),RAW,FUSED,STATE)

if __name__=='__main__':
    main()
