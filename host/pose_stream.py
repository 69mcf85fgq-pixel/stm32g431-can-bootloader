"""Single owner of the CAN client. No unbounded stream files."""
import os
import subprocess
from collections import deque
from pose import ROOT, sample


class Stream:
    def __init__(self, fault_test=False, can_test=False):
        mode='can-fault-stream' if can_test else ('pose-fault-stream' if fault_test else 'pose-stream')
        self.proc = subprocess.Popen(['bash','run.sh',mode],cwd=ROOT,
                                     stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT,bufsize=0)
        os.set_blocking(self.proc.stdout.fileno(),False)
        self.buf=b''
        self.tail=deque(maxlen=600)
        self.message=''
        self.closed=False
        self.log=ROOT/('logs/pose-fault-last.log' if fault_test else 'logs/pose-last.log')
        if can_test:
            self.log=ROOT/'logs/can-fault-last.log'
        self.event=''
        self.detail=''
        self.outages=self.recoveries=0
        self.waiting=False

    def read(self):
        chunk=self.proc.stdout.read(65536)
        if chunk is None:
            return
        if not chunk:
            raise RuntimeError(self.message or '采集进程已退出')
        lines=(self.buf+chunk).split(b'\n')
        self.buf=lines.pop()
        for line in lines:
            text=line.decode(errors='replace')
            event,_,detail=text.partition(',')
            if event in ('IMU_WAIT','IMU_VERIFY','IMU_RESUMED',
                         'CAN_RETRY','CAN_WAIT','CAN_VERIFY','CAN_RESUMED'):
                if event in ('IMU_WAIT','CAN_RETRY','CAN_WAIT') and not self.waiting:
                    self.outages+=1
                    self.waiting=True
                elif event in ('IMU_RESUMED','CAN_RESUMED'):
                    self.recoveries+=1
                    self.waiting=False
                    self.tail.clear()  # do not splice sessions in the saved trace
                # Repeated WAIT is a liveness signal, not a new outage.
                if event!=self.event or event not in ('IMU_WAIT','CAN_WAIT'):
                    print(text,flush=True)
                self.event,self.detail=event,detail
                self.message=text
                yield None
                continue
            r=sample(text)
            if r:
                self.tail.append(line)
                self.message=''
                yield r
            elif text:
                self.message=text
                print(text,flush=True)

    def close(self):
        if self.closed:
            return
        self.closed=True
        self.proc.stdin.close()
        self.proc.stdout.close()
        try:
            self.proc.wait(timeout=1.5)
        except subprocess.TimeoutExpired:
            # sudo may still be reading from the controlling terminal.
            self.proc.terminate()
            self.proc.wait(timeout=2)
        if self.tail:
            name=self.log
            tmp=name.with_suffix('.tmp')
            tmp.write_bytes(b'\n'.join(self.tail)+b'\n')
            tmp.replace(name)
