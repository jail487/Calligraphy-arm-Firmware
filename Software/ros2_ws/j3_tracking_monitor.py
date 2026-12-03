"""Optional conservative J3 diagnostic guard; host feedback is not a hardware E-stop."""
import math
from collections import deque


class J3TrackingMonitor:
    def __init__(self, max_error_deg=.6, max_speed_deg_s=5, window_ms=100,
                 instantaneous_limit_deg_s=15, log_only=False):
        self.max_error=max_error_deg
        self.max_speed=max_speed_deg_s
        self.previous=None
        self.window_ms=window_ms
        self.instantaneous_limit=instantaneous_limit_deg_s
        self.history=deque()
        self.log_only=log_only

    def update(self, recorded):
        events=[]
        def alert(kind, value, limit):
            event={'kind':kind,'value':value,'limit':limit}
            if not self.log_only:
                raise ValueError(f'J3 diagnostic guard: {kind} {value:.3f} > {limit}')
            events.append(event)
        measured=float(recorded['meas_q'][2])
        error=abs(math.degrees(float(recorded['target_q'][2])-measured))
        if error>self.max_error:
            alert('error',error,self.max_error)
        boot=recorded['boot_id']; tick=recorded['feedback_uptime_ms']
        if self.previous:
            old_boot,old_tick,old_measured=self.previous
            if boot!=old_boot:
                if not self.log_only:
                    raise ValueError('J3 diagnostic guard: MCU reboot')
                events.append({'kind':'mcu_reboot','value':boot,'limit':old_boot})
                self.previous=None
                self.history.clear()
            if self.previous is not None and tick>old_tick:
                speed=abs(math.degrees(measured-old_measured))/((tick-old_tick)/1000)
                if speed>self.instantaneous_limit:
                    alert('instantaneous speed',speed,self.instantaneous_limit)
        if self.previous is None or tick>self.previous[1]:
            self.previous=(boot,tick,measured)
            self.history.append((tick,measured))
            while len(self.history)>1 and self.history[1][0] <= tick-self.window_ms:
                self.history.popleft()
            if len(self.history)>1 and tick-self.history[0][0]>=self.window_ms:
                old_tick,old_measured=self.history[0]
                speed=abs(math.degrees(measured-old_measured))/((tick-old_tick)/1000)
                if speed>self.max_speed:
                    alert('window speed',speed,self.max_speed)
        return events
