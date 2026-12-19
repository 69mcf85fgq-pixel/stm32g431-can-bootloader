"""Offline timing of the G431 ROS bridge. Durations use recorder time only."""
from collections import Counter
from math import ceil
from statistics import median

# A board reset can progress from CAN_WAIT to IMU_WAIT without CAN_RESUMED.
FAULTS = {'CAN_RETRY', 'CAN_WAIT', 'IMU_WAIT'}


def analyze(rows):
    """Each row is (kind, recorder_ns, header_ns or None)."""
    packets = {'RAW': [], 'FUSED': []}
    episodes = []
    last = None
    start = None
    for kind, ns, stamp in rows:
        if start is None:
            start = ns
        if last is not None and ns < last:
            raise ValueError('录包时间倒退，无法计算恢复间隔')
        last = ns
        t = ns - start
        if kind in packets:
            packets[kind].append((t, stamp))
            continue
        if kind not in FAULTS:
            continue
        # Repeated waits, retries and changes of fault type describe a single
        # interruption until raw output resumes. Never require RESUMED ordering.
        if not episodes or len(packets['RAW']) > episodes[-1]['RAW']:
            episodes.append({'start': t, 'RAW': len(packets['RAW']),
                             'FUSED': len(packets['FUSED'])})
        episodes[-1].setdefault(kind, t)

    for i, ep in enumerate(episodes):
        end = episodes[i + 1] if i + 1 < len(episodes) else {}
        for k, stream in packets.items():
            if ep[k]:
                ep['prev_' + k] = stream[ep[k]-1][0]
        raw = packets['RAW'][ep['RAW']:end.get('RAW')]
        fused = packets['FUSED'][ep['FUSED']:end.get('FUSED')]
        if raw:
            ep['raw'] = raw[0][0]
            # DDS may deliver fused before its matching raw. Never count an
            # unpaired or stale fused packet as confirmed pose recovery.
            valid = {s for _, s in raw if s > 0}
            for t, s in fused:
                if s in valid:
                    ep['pose'] = t
                    break
    return packets, episodes


def cadence(stream, breaks):
    # Skip only intervals straddling an observed interruption. Other long
    # intervals must remain visible, including delays on otherwise quiet bags.
    spans = [(b[0]-a[0])/1e6 for i,(a,b) in enumerate(zip(stream,stream[1:]),1)
             if i not in breaks]
    if not spans:
        return '间隔样本不足'
    jitter = sorted(abs(d-50) for d in spans)
    return ('%d 个间隔，中位 %.2f ms，P95 绝对偏差 %.2f ms，最长 %.2f ms'
            % (len(spans), median(spans), jitter[ceil(.95*len(spans))-1], max(spans)))


def describe(name, rows):
    packets, events = analyze(rows)
    raw, fused = packets.values()
    if not raw:
        raise ValueError('未录到原始数据，不能评估')
    matched = Counter(s for _,s in raw if s>0) & Counter(s for _,s in fused if s>0)
    print('MCAP', name)
    if name.startswith('can-demo-'):
        print('演示包命名 · 主机模拟丢回复，不能据此推断物理断线时间')
    print('原始 %d 条，融合 %d 条，同时间戳配对 %d 组' % (len(raw),len(fused),sum(matched.values())))
    print('录制端到达间隔（参考 50 ms，剔除跨已记录故障的间隔）')
    for k,title in [('RAW','原始'),('FUSED','融合')]:
        print(title, cadence(packets[k], {e[k] for e in events}))
    if not fused:
        print('未录到融合消息，请核查校准状态和录制范围。')
    if not events:
        print('未录到重试或等待事件，不能据此判定零丢包。')
    for n,e in enumerate(events,1):
        print('事件 %d · 相对录包首条消息' % n)
        for k,label in [('CAN_RETRY','首次 CAN 重试'),('CAN_WAIT','确认 CAN 中断'),
                        ('IMU_WAIT','等待 IMU'),('raw','首条原始数据'),('pose','首条配对姿态')]:
            if k in e:
                print('  %8.4f s  %s' % (e[k]/1e9,label))
        if 'CAN_RETRY' in e and 'CAN_WAIT' not in e:
            print('  未观察到 CAN 中断确认')
        if 'raw' not in e:
            print('  本段未见原始数据恢复')
            continue
        for a,b,label in [('CAN_RETRY','CAN_WAIT','首次重试至中断确认'),
                          ('CAN_WAIT','raw','确认中断至原始数据'),
                          ('raw','pose','原始数据至配对姿态'),
                          ('prev_RAW','raw','原始消息空窗'),
                          ('prev_FUSED','pose','融合消息空窗')]:
            if a in e and b in e:
                delta = e[b]-e[a]
                print('  %s  %.2f ms' % (label,delta/1e6))
        if 'pose' not in e:
            print('  本段未见配对姿态恢复')
        elif e['pose'] < e['raw']:
            print('  融合先于原始到达，负差值仅表示跨话题接收顺序。')
