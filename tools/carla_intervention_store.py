"""Event-centred rolling recorder. Only an intervention creates a recording."""
from collections import deque
import json
from pathlib import Path
import time
import uuid


class EventStore:
    def __init__(self, root, metadata):
        self.root = Path(root)
        self.metadata = metadata
        self.buffer = deque()
        self.mode = None
        self.local = False
        self.deadline = None
        self.folder = self.stream = None
        self.deceleration = self.stop = None
        self.previous_speed = None
        self.events = []

    def add(self, kind, data, now=None):
        now = time.monotonic() if now is None else now
        row = dict(received=now, kind=kind, data=data)
        self.buffer.append(row)
        while self.buffer and now-self.buffer[0]['received'] > 20:
            self.buffer.popleft()
        if kind == 'frame':
            speed = data['speed_mps']
            if self.previous_speed is not None:
                if speed > .5 and speed > self.previous_speed + .1:
                    self.deceleration = self.stop = None
                if self.deceleration is None and self.previous_speed-speed > .08:
                    self.deceleration = row
                if self.previous_speed >= .1 and speed < .1:
                    self.stop = row
            self.previous_speed = speed
        opened = False
        if kind == 'x' and data.get('mode') == 2:
            if self.stream:
                self.finish('next_takeover')
            self.folder = self.root / (time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
            self.folder.mkdir(parents=True)
            self.stream = (self.folder/'records.jsonl').open('x', buffering=1)
            self.local = False
            self.deadline = None
            self.events = []
            self.trigger=now
            self.summary('open_or_interrupted')
            self.root.mkdir(exist_ok=True)
            temp = self.root/'.latest.tmp'
            temp.write_text(self.folder.name+'\n')
            temp.replace(self.root/'latest')
            retained = [r for r in (self.deceleration,self.stop)
                        if r and r['received'] < self.buffer[0]['received']]
            for item in sorted(retained,key=lambda r:r['received']) + list(self.buffer):
                self.write(item)
            opened = True
        if self.stream and not opened:
            self.write(row)
        if kind == 'mode':
            self.mode = data['mode']
            if self.stream and not data['transition']:
                if self.mode == 3:
                    self.local = True
                    self.deadline = None
                elif self.mode == 2 and self.local and self.deadline is None:
                    self.deadline = now + 5
        if self.stream and not self.local and (kind == 'blocked' or
                (kind == 'response' and data.get('target') == 'local' and not data.get('success'))):
            self.finish('takeover_rejected')
        if self.stream and self.deadline is not None and now >= self.deadline:
            self.finish('auto_resumed')

    def write(self, row):
        self.stream.write(json.dumps(row, separators=(',',':'),ensure_ascii=False)+'\n')
        if row['received'] >= self.trigger and row['kind'] in ('x','mode','request','response','blocked'):
            self.events.append(row)

    def summary(self, reason):
        data = dict(self.metadata, end_reason=reason, trigger_monotonic=self.trigger, transitions=self.events,
                    prehistory_s=self.buffer[-1]['received']-self.buffer[0]['received'],
                    deceleration_snapshot=self.deceleration is not None,
                    stop_snapshot=self.stop is not None)
        if reason == 'open_or_interrupted':
            self.initial = {k:data[k] for k in ('prehistory_s','deceleration_snapshot','stop_snapshot')}
        else:
            data.update(self.initial)
        path = self.folder/'summary.tmp'
        path.write_text(json.dumps(data, indent=2, ensure_ascii=False)+'\n')
        path.replace(self.folder/'summary.json')
        lines = ['# G29 개입 사건', '', f'종료 상태: {reason}',
                 f"버튼 직전 연속 기록: {data['prehistory_s']:.1f}초",
                 '감속 시작 후보 보존: ' + str(data['deceleration_snapshot']),
                 '정지 진입 후보 보존: ' + str(data['stop_snapshot']), '',
                 '전환 이력 (원본 시각과 승인 결과)', '']
        for event in self.events:
            lines.append('- ' + event['kind'] + ' ' + json.dumps(event['data'], ensure_ascii=False))
        lines.extend(['', '재분석 자료: records.jsonl. 각 프레임의 missing, 원본 stamp와 frame을 확인한다.',
                      '감속 시작 후보는 속도 관측에 의한 표시이며 원인 모듈 판정에는 당시 계획 자료가 필요하다.'])
        (self.folder/'summary.md').write_text('\n'.join(lines)+'\n')

    def finish(self, reason):
        if self.stream:
            self.stream.close()
            self.summary(reason)
            self.stream = self.folder = self.deadline = None
