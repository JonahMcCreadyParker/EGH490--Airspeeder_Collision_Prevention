#!/usr/bin/env python3
"""Recorded telemetry -> two RViz marker views; no flight-control interfaces."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import StaticTransformBroadcaster
import yaml

from replay_risk_baseline import load
from risk_baseline import MODELS, state_from_history, observed_at, predict, pair_risk, heading_envelope, validate_layers
from directional_envelope import LateralSmoother, selected_envelope

ROOT = Path(__file__).resolve().parents[1]
COLORS = ((0.15,0.75,1.,1.), (1.,0.5,0.15,1.))
LAYER_COLORS = ((0.95,0.35,0.55,1.), (1.,0.8,0.2,1.), (0.2,0.85,0.65,1.))


def find_recording(folder=None):
    if folder is not None:
        summary_path = folder/'summary.json'
        summary = json.loads(summary_path.read_text())
        if not summary.get('completed'):
            raise ValueError('Choose a completed recording.')
    else:
        candidates = sorted((Path.home()/'.ros/airspeeder/px4_laps').glob('race_*/summary.json'),
                            key=lambda p:p.parent.name, reverse=True)
        summary_path = next((p for p in candidates if json.loads(p.read_text()).get('completed')),None)
        if summary_path is None:
            raise ValueError('No completed race recording found; provide --race.')
        summary = json.loads(summary_path.read_text())
    paths = [Path(p)/'positions.csv' for p in summary['vehicle_logs']]
    if len(paths) != 2:
        raise ValueError('Exactly two vehicle logs are required.')
    return summary_path.parent, paths


class Replay:
    """Pure replay state; recorded future is available only for display context."""
    def __init__(self, paths, settings):
        self.lateral_smoother=LateralSmoother()
        self.streams = [load(p) for p in paths]
        self.settings = settings
        settings['layer_fractions'] = list(validate_layers(settings.get('layer_fractions',[0.25,0.5,1.])))
        settings.setdefault('show_layers',True)
        self.start = max(t[0] for t,p in self.streams)+settings['history_s']
        self.end = min(t[-1] for t,p in self.streams)-2.
        if self.end <= self.start:
            raise ValueError('Not enough shared recording for history and prediction horizon.')
        self.offsets = np.linspace(0,2.,41)
        positions = np.concatenate([p for t,p in self.streams])
        self.low, self.high = positions.min(axis=0),positions.max(axis=0)
        self.path_center = (self.low+self.high)/2

    def snapshot(self, stamp, model):
        if not self.start <= stamp <= self.end:
            raise ValueError('Replay time outside common recording interval.')
        s = self.settings
        states = [state_from_history(t,p,stamp,s['history_s'],s['max_gap_s'])
                  for t,p in self.streams]
        actual = [observed_at(t,p,[stamp],s['max_gap_s']) for t,p in self.streams]
        if any(state is None for state in states) or any(p is None for p in actual):
            self.lateral_smoother.reset()
            return None
        risk = pair_risk(states,self.offsets,model,s['pair_clearance_m'],
                         s['response_s'],s['uncertainty_growth_mps'])
        envelope = selected_envelope(states,self.offsets,model,s,self.lateral_smoother,stamp)
        return dict(states=states,actual=[p[0] for p in actual],
                    paths=[predict(state,self.offsets,model) for state in states],
                    risk=risk,envelope=envelope)


class Markers:
    def __init__(self, frame, stamp):
        self.frame,self.stamp = frame,stamp
        self.items = []
        clear = Marker()
        clear.action = Marker.DELETEALL
        self.items.append(clear)

    def add(self, kind, xyz, color, scale, heading=0., text=''):
        m = Marker()
        m.header.frame_id,m.header.stamp = self.frame,self.stamp
        m.ns,m.id,m.type = 'replay',len(self.items),kind
        m.action = Marker.ADD
        m.pose.position.x,m.pose.position.y,m.pose.position.z = map(float,xyz)
        m.pose.orientation.z,m.pose.orientation.w = math.sin(heading/2),math.cos(heading/2)
        m.scale.x,m.scale.y,m.scale.z = map(float,scale)
        m.color.r,m.color.g,m.color.b,m.color.a = map(float,color)
        m.text = text
        self.items.append(m)
        return m

    def line(self, points, color, width=0.08, xyz=(0,0,0), heading=0.):
        m = self.add(Marker.LINE_STRIP,xyz,color,(width,0,0),heading)
        m.points = [Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in points]
        return m

    def text(self, text, xy, size, color=(0.95,0.95,0.95,1.)):
        return self.add(Marker.TEXT_VIEW_FACING,(*xy,0.3),color,(0,0,size),text=text)

    def ellipse(self, centre, axes, heading, color, width):
        theta = np.linspace(0,2*math.pi,121)
        points = np.column_stack((axes[0]*np.cos(theta),axes[1]*np.sin(theta),theta*0+0.1))
        self.line(points,color,width,centre,heading)

    def layers(self, centre, axes, heading, fractions, width):
        """Draw disjoint filled projected bands, with all lengths in metres."""
        inner = 0.
        theta = np.linspace(0,2*math.pi,121)
        for index,outer in enumerate(validate_layers(fractions)):
            color = LAYER_COLORS[index]
            m = self.add(Marker.TRIANGLE_LIST,centre,(*color[:3],0.17),(1,1,1),heading)
            m.ns = f'layer_{index+1}_fill'
            def point(angle,fraction):
                return Point(x=float(axes[0]*math.cos(angle)*fraction),
                             y=float(axes[1]*math.sin(angle)*fraction),z=0.03)
            for a,b in zip(theta[:-1],theta[1:]):
                if inner == 0:
                    m.points.extend([point(a,0),point(a,outer),point(b,outer)])
                else:
                    m.points.extend([point(a,inner),point(a,outer),point(b,outer),
                                     point(a,inner),point(b,outer),point(b,inner)])
            self.ellipse(centre,np.asarray(axes)*outer,heading,color,width)
            self.items[-1].ns = f'layer_{index+1}_boundary'
            inner = outer

    def vehicle(self, centre, heading, color):
        # Existing X500 motor centres and rotor collision-box half length.
        # Simplified footprint at metre scale, not a fitted Airspeeder model.
        for x in (-0.174,0.174):
            for y in (-0.174,0.174):
                self.line([(0,0,0.2),(x,y,0.2)],color,0.025,centre,heading)
                c,s = math.cos(heading),math.sin(heading)
                rotor = (centre[0]+c*x-s*y,centre[1]+s*x+c*y,centre[2]+0.2)
                self.ellipse(rotor,(0.1396153846,0.1396153846),0.,color,0.015)
        self.add(Marker.ARROW,centre,color,(0.42,0.055,0.08),heading)

    def envelope(self,centre,vehicle,heading,fractions,show_layers,color,width):
        """Render the geometry used by the risk calculation at metre scale."""
        if vehicle.get('shape')!='directional':
            axes=np.array(vehicle['issue_semi_axes_m'])
            if show_layers:self.layers(centre,axes,heading,fractions,width)
            self.ellipse(centre,axes,heading,color,width)
            return
        extents=vehicle['issue_extents_m'];theta=np.linspace(0,2*math.pi,121)
        x=np.cos(theta)*np.where(np.cos(theta)>=0,extents[0],extents[1])
        y=np.sin(theta)*np.where(np.sin(theta)>=0,extents[2],extents[3])
        outline=np.column_stack((x,y,theta*0+.1))
        if show_layers:
            inner=0.
            for index,outer in enumerate(validate_layers(fractions)):
                tint=LAYER_COLORS[index]
                fill=self.add(Marker.TRIANGLE_LIST,centre,(*tint[:3],.17),(1,1,1),heading)
                fill.ns=f'layer_{index+1}_fill'
                def point(j,f):
                    return Point(x=float(x[j]*f),y=float(y[j]*f),z=.03)
                for j in range(len(theta)-1):
                    fill.points.extend([point(j,inner),point(j,outer),point(j+1,outer),
                                        point(j,inner),point(j+1,outer),point(j+1,inner)])
                self.line(outline*np.array([outer,outer,1.]),tint,width,centre,heading)
                self.items[-1].ns=f'layer_{index+1}_boundary'
                inner=outer
        self.line(outline,color,width,centre,heading)

    def message(self):
        return MarkerArray(markers=self.items)


def number(value, suffix='s'):
    return 'none in 2 s' if value is None else f'{value:.2f} {suffix}'


class ReplayNode(Node):
    def __init__(self, replay):
        super().__init__('race_replay_view')
        self.replay = replay
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.track = self.create_publisher(MarkerArray,'/race_replay/track',qos)
        self.comparison = self.create_publisher(MarkerArray,'/race_replay/envelopes',qos)
        self.transforms = StaticTransformBroadcaster(self)
        frames = []
        for frame in ('replay_world','envelope_comparison'):
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = 'race_replay_origin'
            transform.child_frame_id = frame
            transform.transform.rotation.w = 1.
            frames.append(transform)
        self.transforms.sendTransform(frames)
        # Constant comparison centres and view scale: no automatic resizing.
        # Choose a common layout using sampled recording-wide relative speed.
        # This affects display framing only, never predictor/envelope inputs.
        max_relative_speed = 0.;max_own_speed=0.;max_acceleration=0.
        for stamp in np.arange(replay.start,replay.end,0.5):
            states = [state_from_history(t,p,stamp,replay.settings['history_s'],
                       replay.settings['max_gap_s']) for t,p in replay.streams]
            if all(state is not None for state in states):
                max_own_speed=max(max_own_speed,*[float(np.linalg.norm(state[1])) for state in states])
                max_acceleration=max(max_acceleration,*[float(np.linalg.norm(state[2])) for state in states])
                max_relative_speed = max(max_relative_speed,
                                         float(np.linalg.norm(states[1][1]-states[0][1])))
        s = replay.settings
        self.extent = max(s['pair_axes_m'])+max_relative_speed*s['response_s']+2*s['uncertainty_growth_mps']
        if s.get('envelope_model')=='directional':
            allowance=max(s.get('forward_time_s',.5),s.get('rear_time_s',.1),s.get('lateral_time_s',.5))
            self.extent=max(s['pair_axes_m'])+max_own_speed*allowance+.5*max_acceleration*allowance**2+2*s['uncertainty_growth_mps']
            self.extent+=max(s.get('lateral_uncertainty_m',[0.,0.]))
        self.extent = max(5.,self.extent*1.15)
        self.centres = [(-self.extent-2.,0.,0.),(self.extent+2.,0.,0.)]

    def render(self, stamp, model):
        data = self.replay.snapshot(stamp,model)
        now = self.get_clock().now().to_msg()
        track, comparison = Markers('replay_world',now),Markers('envelope_comparison',now)
        elapsed = stamp-self.replay.start
        title = f'{model} / {self.replay.settings.get("envelope_model","symmetric")} | recorded +{elapsed:.1f} s | sample time {stamp:.3f} s'
        low, high = self.replay.low,self.replay.high
        for i,(times,positions) in enumerate(self.replay.streams):
            # Full recorded lap is display context, never predictor input.
            flat = positions.copy();flat[:,2] = 0.
            track.line(flat[::max(1,len(flat)//1500)],(*COLORS[i][:3],0.22),1.2)
            end = np.searchsorted(times,stamp,side='right')
            trail = flat[:end]
            if len(trail):
                track.line(trail[::max(1,len(trail)//1500)],COLORS[i],1.6)
        track.text(title,(self.replay.path_center[0],high[1]+80),20)
        if data is None:
            warning = 'TELEMETRY GAP — predictions/envelopes unavailable'
            track.text(warning,(self.replay.path_center[0],high[1]+45),12,(1.,0.3,0.3,1.))
            comparison.text(warning,(0,0),0.7)
            self.track.publish(track.message());self.comparison.publish(comparison.message())
            return title+'\n'+warning
        cpa = data['risk']['cv_cpa']
        separation = np.linalg.norm(data['actual'][1]-data['actual'][0])
        pair_entry = data['envelope']['first_entry_s']
        metrics = (f'Separation {separation:.2f} m | CV d_CPA {cpa["window_dcpa"]:.2f} m '
                   f'@ {cpa["window_tcpa"]:.2f} s (2 s window)\n'
                   f'CV future d_CPA {cpa["dcpa"]:.2f} m | T_CPA {cpa["tcpa"]:.2f} s\n'
                   f'Heading envelope first entry: {number(pair_entry)}\n'
                   f'Fixed sphere min clearance {data["risk"]["fixed"]["minimum_clearance_m"]:.2f} m | '
                   f'dynamic sphere {data["risk"]["dynamic"]["minimum_clearance_m"]:.2f} m')
        track.text(
            f'Separation {separation:.2f} m | 2 s CV CPA {cpa["window_dcpa"]:.2f} m @ {cpa["window_tcpa"]:.2f} s\n'
            f'Heading entry: {number(pair_entry)} | full metrics in playback controls',
            (self.replay.path_center[0],high[1]+30),18)
        track.text('Dim lines: complete recorded lap | bright: observed trail | white: forecast\n'
                   'Top-down projection in metres; track position glyphs enlarged for visibility',
                   (self.replay.path_center[0],low[1]-65),16)
        s = self.replay.settings
        comparison.text(title,(0,self.extent+3.8),0.8)
        comparison.text('COMBINED PAIR-CLEARANCE ENVELOPES — experimental, not collision probability\n'
                        'Stationary X500 footprint; forward = up; 1 m grid; common fixed scale',
                        (0,self.extent+2.1),0.6)
        details = []
        for i,vehicle in enumerate(data['envelope']['per_vehicle']):
            heading = vehicle['heading_rad']
            xyz = data['actual'][i].copy();xyz[2] = 0.2
            track.add(Marker.ARROW,xyz,COLORS[i],(3,1,1),heading)
            track.text(f'V{i+1}',(xyz[0],xyz[1]+12),16,COLORS[i])
            path = data['paths'][i].copy();path[:,2] = 0.5
            track.line(path,(1.,1.,1.,1.),1.6)
            axes = np.array(vehicle['issue_semi_axes_m'])
            track.envelope((*data['states'][i][0][:2],0.),vehicle,heading,s['layer_fractions'],
                           s['show_layers'],COLORS[i],.25)
            centre = self.centres[i]
            # Common body-relative display, longitudinal +X rotated to screen up.
            comparison.vehicle(centre,math.pi/2,COLORS[i])
            breached = vehicle['first_entry_s'] is not None
            color = (1.,0.2,0.3,1.) if breached else COLORS[i]
            comparison.envelope(centre,vehicle,math.pi/2,s['layer_fractions'],s['show_layers'],color,.055)
            if s['uncertainty_growth_mps'] > 0 and vehicle.get('shape')!='directional':
                comparison.ellipse(centre,axes+2*s['uncertainty_growth_mps'],
                                   math.pi/2,(*color[:3],0.4),0.035)
            # Scale ruler in metres, never normalized to fit either vehicle.
            ruler_y = -self.extent-1.
            comparison.line([(centre[0]-1,ruler_y,0),(centre[0]+1,ruler_y,0)],COLORS[i],0.05)
            comparison.text('2 m',(centre[0],ruler_y-0.5),0.55)
            detail = (f'V{i+1} | semi-axes L/W/Z: {axes[0]:.2f}/{axes[1]:.2f}/{axes[2]:.2f} m\n'
                      f'Entry: {number(vehicle["first_entry_s"])} | duration {vehicle["breach_duration_s"]:.2f} s\n'
                      f'Normalized clearance: {vehicle["minimum_normalized_clearance"]:.3f}\n'
                      f'Heading: {"isotropic fallback" if vehicle["isotropic_fallback"] else "motion direction"}\n'
                      f'Current region: {vehicle["current_layer"] or "outside"}')
            comparison.text(detail,(centre[0],-self.extent-3.1),0.6)
            layer_detail = '\n'.join(
                f'L{layer["layer"]} {100*layer["inner_fraction"]:.0f}–{100*layer["outer_fraction"]:.0f}%: '
                f'entry ≤{100*layer["outer_fraction"]:.0f}% {number(layer["first_entry_s"])}; '
                f'time in region {layer["region_duration_s"]:.2f} s'
                for layer in vehicle['layers'])
            details.append(detail+'\n'+layer_detail)
        fractions = s['layer_fractions']
        comparison.text(
            f'Pair base axes {s["pair_axes_m"]} m | response {s["response_s"]} s | '
            f'uncertainty growth {s["uncertainty_growth_mps"]} m/s\n'
            f'Layers: pink 0–{100*fractions[0]:.0f}% | gold {100*fractions[0]:.0f}–{100*fractions[1]:.0f}% | '
            f'green {100*fractions[1]:.0f}–100% (radial distance; geometry colors only)\n'
            'Solid = issue envelope; faint = +2 s when inflation > 0. Red = entry, not an advisory level.\n'
            'Simplified X500: motor span 0.348 m + rotor footprint 0.279 m; visual only.',
            (0,-self.extent-6.4),0.45)
        self.track.publish(track.message());self.comparison.publish(comparison.message())
        return title+'\n'+metrics+'\n\n'+'\n\n'.join(details)


def rviz_config(frame,topic,centre,scale,title,x):
    return {
        'Panels':[{'Class':'rviz_common/Displays','Name':'Displays'}],
        'Visualization Manager':{
            'Class':'','Enabled':True,'Name':'root',
            'Global Options':{'Fixed Frame':frame,'Background Color':'25; 29; 38','Frame Rate':20},
            'Displays':[
                {'Class':'rviz_default_plugins/Grid','Name':'Metre grid','Enabled':True,
                 'Cell Size':1 if 'envelope' in frame else 100,
                 'Plane Cell Count':100,'Color':'65; 70; 80','Alpha':0.35,
                 'Reference Frame':'<Fixed Frame>'},
                {'Class':'rviz_default_plugins/MarkerArray','Name':title,'Enabled':True,
                 'Topic':{'Value':topic,'Depth':1,'Reliability Policy':'Reliable',
                          'Durability Policy':'Transient Local','History Policy':'Keep Last'},
                 'Namespaces':{}}],
            'Tools':[{'Class':'rviz_default_plugins/MoveCamera'},
                     {'Class':'rviz_default_plugins/Measure'},
                     {'Class':'rviz_default_plugins/Select'}],
            'Views':{'Current':{'Class':'rviz_default_plugins/TopDownOrtho',
                     'Name':'Current View','Target Frame':'<Fixed Frame>',
                     'Scale':float(scale),'X':float(centre[0]),'Y':float(centre[1]),
                     'Angle':0.,'Near Clip Distance':0.01}},
        },
        'Window Geometry':{'Width':940,'Height':850,'X':x,'Y':30,
                           'Hide Left Dock':True,'Hide Right Dock':True}}


def make_layer_controls(replay, on_change, settings_path):
    """Live percent controls; persist only when Save layer defaults is pressed."""
    from PyQt5 import QtCore, QtWidgets
    class LayerControls(QtWidgets.QGroupBox):
        def __init__(self):
            super().__init__('Envelope layers — radial boundaries, outer envelope = 100%')
            layout = QtWidgets.QVBoxLayout(self)
            self.visible = QtWidgets.QCheckBox('Show filled layers in both RViz views')
            self.visible.setChecked(replay.settings['show_layers'])
            layout.addWidget(self.visible)
            self.inner_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            self.middle_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            self.inner_slider.setRange(1,98);self.middle_slider.setRange(2,99)
            fractions = replay.settings['layer_fractions']
            inner = min(98,max(1,round(100*fractions[0])))
            middle = min(99,max(inner+1,round(100*fractions[1])))
            self.inner_slider.setValue(inner);self.middle_slider.setValue(middle)
            for name,slider in (('Inner boundary',self.inner_slider),
                                ('Middle boundary',self.middle_slider)):
                row = QtWidgets.QHBoxLayout()
                row.addWidget(QtWidgets.QLabel(name));row.addWidget(slider)
                layout.addLayout(row)
            self.ranges = QtWidgets.QLabel()
            layout.addWidget(self.ranges)
            buttons = QtWidgets.QHBoxLayout()
            self.reset_button = QtWidgets.QPushButton('Reset to 25% / 50%')
            self.save_button = QtWidgets.QPushButton('Save layer defaults')
            buttons.addWidget(self.reset_button);buttons.addWidget(self.save_button)
            layout.addLayout(buttons)
            self.status = QtWidgets.QLabel('Changes apply immediately, including while paused.')
            self.status.setWordWrap(True);layout.addWidget(self.status)
            self.inner_slider.valueChanged.connect(self.update_layers)
            self.middle_slider.valueChanged.connect(self.update_layers)
            self.visible.toggled.connect(self.update_layers)
            self.reset_button.clicked.connect(self.reset_layers)
            self.save_button.clicked.connect(self.save_layers)
            self.update_layers()

        def update_layers(self, *_):
            inner,middle = self.inner_slider.value(),self.middle_slider.value()
            for slider in (self.inner_slider,self.middle_slider):
                slider.blockSignals(True)
            self.inner_slider.setRange(1,middle-1)
            self.middle_slider.setRange(inner+1,99)
            for slider in (self.inner_slider,self.middle_slider):
                slider.blockSignals(False)
            replay.settings['layer_fractions'] = list(validate_layers((inner/100,middle/100,1.)))
            replay.settings['show_layers'] = self.visible.isChecked()
            self.ranges.setText(f'Layer 1: 0–{inner}%   |   Layer 2: {inner}–{middle}%   |   '
                                f'Layer 3: {middle}–100%')
            on_change()

        def reset_layers(self):
            for slider in (self.inner_slider,self.middle_slider):
                slider.blockSignals(True)
            self.inner_slider.setRange(1,98);self.middle_slider.setRange(2,99)
            self.inner_slider.setValue(25);self.middle_slider.setValue(50)
            for slider in (self.inner_slider,self.middle_slider):
                slider.blockSignals(False)
            self.update_layers()

        def save_layers(self):
            try:
                settings = json.loads(settings_path.read_text())
                for key in ('layer_fractions','show_layers'):
                    settings[key] = replay.settings[key]
                settings_path.write_text(json.dumps(settings,indent=2)+'\n')
                self.status.setText(f'Layer defaults saved to {settings_path}')
            except (OSError,ValueError) as error:
                self.status.setText(f'Could not save layer defaults: {error}')
    return LayerControls()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--race',type=Path,help='Completed race folder; default latest completed race')
    parser.add_argument('--settings',type=Path,default=ROOT/'simulation/replay/risk_view.json')
    parser.add_argument('--no-rviz',action='store_true')
    parser.add_argument('--headless',action='store_true',help='Publish without the playback control window')
    parser.add_argument('--duration',type=float,help='Exit after this many wall seconds (smoke check)')
    parser.add_argument('--start-offset',type=float,default=0.,help='Initial seconds into the shared replay interval')
    parser.add_argument('--model',choices=MODELS,default='CV')
    parser.add_argument('--envelope-model',choices=('directional','symmetric'))
    args = parser.parse_args()
    folder,paths = find_recording(args.race)
    settings = json.loads(args.settings.read_text())
    if args.envelope_model:settings['envelope_model']=args.envelope_model
    positive = ['history_s','max_gap_s','heading_speed_floor_mps']
    if any(not math.isfinite(settings[k]) or settings[k] <= 0 for k in positive):
        parser.error('History, gap and heading speed floor must be positive and finite.')
    # Validate axes, response and uncertainty through the baseline geometry.
    dummy = (np.zeros(3),np.zeros(3),np.zeros(3))
    heading_envelope([dummy,dummy],[0.,2.],'CV',settings['pair_axes_m'],
                     settings['response_s'],settings['uncertainty_growth_mps'],settings['heading_speed_floor_mps'])
    if not math.isfinite(settings['pair_clearance_m']) or settings['pair_clearance_m'] <= 0:
        parser.error('Pair clearance must be positive and finite.')
    replay = Replay(paths,settings)
    selected_envelope([dummy,dummy],[0.,2.],'CV',settings)
    if not math.isfinite(args.start_offset) or not 0 <= args.start_offset <= replay.end-replay.start:
        parser.error('Start offset must lie inside the shared replay interval.')
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error('Duration must be positive and finite.')
    initial_time = replay.start+args.start_offset
    rclpy.init(args=[])
    node = ReplayNode(replay)
    processes = []
    temporary = tempfile.TemporaryDirectory(prefix='airspeeder_rviz_')
    try:
        node.render(initial_time,args.model)
        if not args.no_rviz:
            configs = [
                rviz_config('replay_world','/race_replay/track',replay.path_center,
                            min(800/(replay.high[0]-replay.low[0]+160),
                                660/(replay.high[1]-replay.low[1]+220)),'Recorded race',0),
                rviz_config('envelope_comparison','/race_replay/envelopes',(0,-1),
                            min(800/(4*node.extent+10),660/(2*node.extent+14)),
                            'Side-by-side envelopes',950)]
            for i,config in enumerate(configs):
                path = Path(temporary.name)/f'view_{i}.rviz'
                path.write_text(yaml.safe_dump(config,sort_keys=False))
                processes.append(subprocess.Popen(
                    ['rviz2','-d',str(path),'--ros-args','-r',f'__node:=race_replay_rviz_{i}',
                     '-p','use_sim_time:=false']))
        node.get_logger().info(f'Replaying {folder}; markers on /race_replay/track and /race_replay/envelopes')
        if args.headless:
            before = time.monotonic()
            while rclpy.ok() and (args.duration is None or time.monotonic()-before < args.duration):
                elapsed = time.monotonic()-before
                node.render(min(initial_time+elapsed,replay.end),args.model)
                rclpy.spin_once(node,timeout_sec=0.08)
        else:
            from PyQt5 import QtCore, QtWidgets
            app = QtWidgets.QApplication([])
            window = QtWidgets.QWidget()
            window.setWindowTitle('Airspeeder recorded race — playback and risk metrics')
            layout = QtWidgets.QVBoxLayout(window)
            layout.addWidget(QtWidgets.QLabel(
                f'Recording: {folder.name}\nExperimental envelope settings: {args.settings}\n'
                'Replay only — no connection to flight control. Both RViz windows share this timeline.'))
            row = QtWidgets.QHBoxLayout()
            play = QtWidgets.QPushButton('Play')
            speed = QtWidgets.QComboBox();speed.addItems(['0.25','0.5','1','2','4'])
            speed.setCurrentText('1')
            model = QtWidgets.QComboBox();model.addItems(list(MODELS))
            model.setCurrentText(args.model)
            row.addWidget(play);row.addWidget(QtWidgets.QLabel('Speed'));row.addWidget(speed)
            row.addWidget(QtWidgets.QLabel('Predictor'));row.addWidget(model)
            layout.addLayout(row)
            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(0,round((replay.end-replay.start)*100))
            slider.setValue(round(args.start_offset*100))
            layout.addWidget(slider)
            text = QtWidgets.QPlainTextEdit();text.setReadOnly(True)
            layout.addWidget(text)
            state = dict(playing=False,stamp=initial_time,previous=time.monotonic(),dirty=True)
            layers = make_layer_controls(replay,lambda:state.update(dirty=True),args.settings)
            layout.insertWidget(layout.indexOf(text),layers)
            def toggle():
                state['playing'] = not state['playing']
                state['previous'] = time.monotonic()
                play.setText('Pause' if state['playing'] else 'Play')
            def seek(value):
                state['stamp'] = min(replay.end,replay.start+value/100)
                state['dirty'] = True
                state['previous'] = time.monotonic()
            play.clicked.connect(toggle)
            slider.valueChanged.connect(seek)
            model.currentTextChanged.connect(lambda _:state.update(dirty=True))
            before = time.monotonic()
            def tick():
                now = time.monotonic();dt = min(0.5,now-state['previous'])
                state['previous'] = now
                if state['playing'] and not slider.isSliderDown():
                    state['stamp'] = min(replay.end,state['stamp']+dt*float(speed.currentText()))
                    state['dirty'] = True
                    slider.blockSignals(True);slider.setValue(round((state['stamp']-replay.start)*100));slider.blockSignals(False)
                    if state['stamp'] >= replay.end:
                        state['playing'] = False;play.setText('Play')
                if state['dirty']:
                    text.setPlainText(node.render(state['stamp'],model.currentText()))
                    state['dirty'] = False
                rclpy.spin_once(node,timeout_sec=0)
                if args.duration is not None and now-before >= args.duration:
                    app.quit()
            timer = QtCore.QTimer();timer.timeout.connect(tick);timer.start(100)
            window.resize(800,860);window.show()
            app.exec()
    except KeyboardInterrupt:
        pass
    finally:
        for p in processes:
            p.terminate()
        for p in processes:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill();p.wait()
        temporary.cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
