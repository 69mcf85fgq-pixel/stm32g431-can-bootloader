"""The acquisition thread owns CAN and ROS. GTK only reads a bounded preview."""
import select
import threading
import time
from collections import deque
from dataclasses import dataclass

from imu_ros import Bridge
from pose import Pose
from pose_stream import Stream


@dataclass(frozen=True)
class Frame:
    t: float
    accel: float
    q: object
    warning: str
    bias: object


class Acquisition:
    def __init__(self, stream_factory=Stream):
        self.origin=time.monotonic()
        self.factory=stream_factory
        self.cancel=threading.Event()
        self.lock=threading.Lock()
        self.frames=deque(maxlen=80)
        self.skipped=0
        self.error=''
        self.thread=threading.Thread(target=self.run,name='g431-publisher')
        self.thread.start()

    def push(self,item):
        with self.lock:
            if len(self.frames)==self.frames.maxlen:
                self.skipped+=1
            self.frames.append(item)

    def pull(self):
        with self.lock:
            result=list(self.frames)
            self.frames.clear()
            return result

    def run(self):
        bridge=stream=None
        try:
            pose=Pose()
            bridge=Bridge()
            stream=self.factory()
            last=None
            while not self.cancel.is_set():
                ready,_,_=select.select([stream.proc.stdout],[],[],.1)
                if not ready:
                    if last is not None and time.monotonic()-last>4:
                        raise RuntimeError('采集端 4 秒无输出，请检查 USB 后重新采集')
                    continue
                for row in stream.read():
                    last=time.monotonic()
                    t=last-self.origin
                    if row is None:
                        bridge.event(stream.event,stream.detail)
                        if pose.count:pose.invalidate()
                        self.push((t,stream.event,stream.detail))
                    else:
                        pose.add(row)
                        bridge.send(pose)
                        self.push(Frame(t,pose.raw_norm*9.80665,pose.q,pose.warning,pose.bias))
        except Exception as exc:
            self.error=str(exc)
        finally:
            for resource in (stream,bridge):
                if resource:
                    try:resource.close()
                    except Exception as exc:self.error=self.error or str(exc)

    def close(self):
        self.cancel.set()
        self.thread.join()
