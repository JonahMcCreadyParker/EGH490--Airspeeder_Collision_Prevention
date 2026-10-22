"""Recorded positions drive existing dashboard risk; never synthesize PX4 topics."""
from collections import deque
import numpy as np
import time
from std_msgs.msg import String
from dashboard_backend import LiveObserver
from dashboard_replay import Recording


class ReplayObserver(LiveObserver):
    def __init__(self,settings,settings_path,race):
        self.recording=Recording(race,settings)
        self.indices=[0,0]
        self.last_recorded=None
        self.last_clock_receipt=0.
        self.generation=None
        super().__init__(settings,settings_path,subscribe_px4=False)
        self.source='replay'
        self.subscriptions_.append(self.create_subscription(String,'/airspeeder/replay/state',self.replay_status,10))

    def replay_status(self,msg):
        import json
        try:
            self.replay_state=json.loads(msg.data)
            generation=self.replay_state.get('generation')
            if self.generation is not None and generation!=self.generation:self.last_recorded=None
            self.generation=generation
        except (ValueError,TypeError):pass

    def on_clock(self,msg):
        stamp=msg.clock.sec+msg.clock.nanosec/1e9
        # Discontinuous seeks in either direction start a new causal scoring run.
        if self.last_recorded is None or stamp<self.last_recorded or stamp-self.last_recorded>.5:
            self.indices=[0,0]
            self.history=[deque(maxlen=160),deque(maxlen=160)]
            self.trails=[[],[]];self.vehicles=[None,None]
            self.reset_scoring()
        self.last_recorded=stamp
        self.last_clock_receipt=time.monotonic()
        if self.clock!=stamp:self.clock_advanced=self.last_clock_receipt
        self.clock=stamp
        for i,(times,positions) in enumerate(self.recording.streams):
            end=int(np.searchsorted(times,stamp,side='right'))
            # Retain all displayed trail context, but score / fit only after seek history.
            begin=self.indices[i]
            if begin==0:begin=max(0,int(np.searchsorted(times,stamp-self.settings['history_s']-.1)))
            for j in range(begin,end):
                self.history[i].append((float(times[j]),positions[j]))
                self.prediction_errors.observe(i,float(times[j]),positions[j])
                self.trails[i].append(positions[j])
            self.indices[i]=end

    def observation(self):
        if self.clock is None or time.monotonic()-self.last_clock_receipt>1.5:
            return None,'Waiting for replay renderer clock'
        states=self.recording.states(self.clock)
        if states is None:return None,'Recorded telemetry gap / insufficient causal history'
        for i,(position,velocity,acceleration) in enumerate(states):
            self.vehicles[i]=dict(position=position.tolist(),velocity=velocity.tolist(),
                speed_mps=float(np.linalg.norm(velocity)),sample_time_s=self.clock,
                arrival_wall=self.last_clock_receipt)
        return (self.clock,states),'Recorded telemetry · paused' if self.replay_state and self.replay_state.get('paused') else 'Recorded telemetry'

    def format_race(self):
        r=self.replay_state or {}
        lines=[f'RECORDED RACE · {self.recording.folder.name}',
               f'Recorded sample time: {self.clock if self.clock is not None else "waiting"} s',
               f'Shared lap interval: {self.recording.start:.3f}–{self.recording.end:.3f} s',
               f'Playback: {"paused" if r.get("paused") else "playing"} · 1×',
               'Takeoff / landing are outside the shared positions.csv lap interval.',
               'Below are final original-run results, not progress at the replay cursor.','']
        for i,summary in enumerate(self.recording.vehicle_summaries):
            lines.extend([f'VEHICLE {i+1} · original recording',
                          f'Lap completed: {summary.get("lap_completed")}',
                          f'Sampled lap duration: {summary.get("sampled_lap_duration_s")} s',
                          f'Waypoint checks: {summary.get("waypoint_checks","unavailable")}',
                          f'All waypoints passed: {summary.get("all_waypoints_passed")}',
                          f'Maximum cross-track error: {summary.get("max_cross_track_m")} m',
                          f'LAP maximum reference error: {summary.get("lap_maximum_reference_error_m")} m',
                          f'LAP minimum interior speed: {summary.get("lap_minimum_interior_speed_mps")} m/s',
                          '(Interior excludes first/last 120 m of logged LAP reference progress.)',''])
        return '\n'.join(lines)
