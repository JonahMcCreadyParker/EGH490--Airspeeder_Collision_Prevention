#!/usr/bin/env python3
"""Live read-only observer. PX4 telemetry is the only motion input to risk."""
import argparse
from collections import deque
import json
import math
import signal
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray, Marker
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from bend_lap_geometry import WorldFrame, LocalFrame, load_lap
from race_replay_view import Markers, COLORS, ROOT, number
from risk_baseline import MODELS, CT_SPEED_FLOOR_MPS, coordinated_turn_rate, state_from_history, predict, pair_risk, heading_envelope, validate_layers
from live_prediction_errors import LivePredictionErrors
from directional_envelope import ENVELOPE_MODELS, LateralSmoother, selected_envelope


def topic(name, cls):
    version = getattr(cls,'MESSAGE_VERSION',0)
    return name+(f'_v{version}' if version else '')


class LiveObserver(Node):
    def __init__(self, settings, settings_path=None,subscribe_px4=True):
        super().__init__('airspeeder_live_observer')
        self.settings = settings
        self.settings_path=settings_path
        self.control_status='Layer adjustments apply live; Save defaults persists them.'
        settings['layer_fractions'] = list(validate_layers(settings.get('layer_fractions',[.25,.5,1.])))
        dummy=(np.zeros(3),np.zeros(3),np.zeros(3))
        selected_envelope([dummy,dummy],[0.,2.],'CV',settings)
        self.model = 'CV'
        self.world = WorldFrame.from_sdf(ROOT/'simulation/worlds/bend_px4_race.sdf')
        self.history = [deque(maxlen=160),deque(maxlen=160)]
        self.trails = [[],[]]
        self.vehicles = [None,None]
        self.origins = [None,None]
        self.statuses = [None,None]
        self.clock = None
        self.clock_advanced = 0.
        self.race = None
        self.race_arrival = 0.
        self.lifecycle={}
        self.source='live'
        self.replay_state=None
        self.offsets = np.linspace(0,2,41)
        self.prediction_errors=LivePredictionErrors(settings['max_gap_s'])
        self.lateral_smoother=LateralSmoother()
        self.last_error_report=0.
        self.error_rows=[]
        marker_qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.track_pub = self.create_publisher(MarkerArray,'/airspeeder/dashboard/track',marker_qos)
        self.envelope_pub = self.create_publisher(MarkerArray,'/airspeeder/dashboard/envelopes',marker_qos)
        self.state_pub = self.create_publisher(String,'/airspeeder/dashboard/state',10)
        self.subscriptions_ = []
        for i in range(2) if subscribe_px4 else ():
            self.subscriptions_.append(self.create_subscription(
                VehicleLocalPosition,topic(f'/vehicle_{i+1}/fmu/out/vehicle_local_position',VehicleLocalPosition),
                lambda msg,n=i:self.position(msg,n),qos_profile_sensor_data))
            self.subscriptions_.append(self.create_subscription(
                VehicleStatus,topic(f'/vehicle_{i+1}/fmu/out/vehicle_status',VehicleStatus),
                lambda msg,n=i:self.status(msg,n),qos_profile_sensor_data))
        self.subscriptions_.append(self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data))
        self.subscriptions_.append(self.create_subscription(String,'/airspeeder/dashboard/control',self.control,10))
        self.subscriptions_.append(self.create_subscription(String,'/airspeeder/race/metrics',self.race_metrics,10))
        self.subscriptions_.append(self.create_subscription(String,'/airspeeder/dashboard/lifecycle',
            self.on_lifecycle,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        self.transforms = StaticTransformBroadcaster(self)
        transforms = []
        for frame in ('dashboard_world','dashboard_envelopes'):
            t = TransformStamped()
            t.header.frame_id='airspeeder_dashboard_origin';t.child_frame_id=frame
            t.transform.rotation.w=1.
            transforms.append(t)
        self.transforms.sendTransform(transforms)
        # Context only: never supplied to predictor, state fit or envelope.
        self.route = np.array(load_lap(ROOT/'simulation/routes/bend_lap_path_raw.csv'))
        self.timer = self.create_timer(.1,self.update)

    def reset_scoring(self):
        self.lateral_smoother=LateralSmoother()
        self.prediction_errors=LivePredictionErrors(self.settings['max_gap_s'])
        self.error_rows=[]
        self.last_error_report=0.

    def on_clock(self,msg):
        stamp = msg.clock.sec+msg.clock.nanosec/1e9
        if self.clock is not None and stamp < self.clock:
            self.history=[deque(maxlen=160),deque(maxlen=160)]
            self.trails=[[],[]];self.vehicles=[None,None];self.origins=[None,None]
            self.race=None
            self.reset_scoring()
        if self.clock != stamp:
            self.clock_advanced=time.monotonic()
        self.clock=stamp

    def status(self,msg,i):
        if msg.system_id != i+1:
            self.statuses[i]=None
            return
        self.statuses[i]=(msg,time.monotonic())

    def position(self,p,i):
        fields=(p.x,p.y,p.z,p.vx,p.vy,p.vz,p.ref_lat,p.ref_lon,p.ref_alt)
        valid = (p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid
                 and p.xy_global and p.z_global and all(math.isfinite(x) for x in fields)
                 and -90 <= p.ref_lat <= 90 and -180 <= p.ref_lon <= 180)
        if not valid:
            self.vehicles[i]=None;self.history[i].clear()
            self.reset_scoring()
            return
        stamp=p.timestamp_sample/1e6
        origin=(p.xy_reset_counter,p.z_reset_counter,p.ref_timestamp,p.ref_lat,p.ref_lon,p.ref_alt)
        if self.origins[i] != origin:
            self.history[i].clear();self.origins[i]=origin
            self.reset_scoring()
        if self.history[i] and stamp <= self.history[i][-1][0]:
            return
        frame=LocalFrame(self.world,p.ref_lat,p.ref_lon,p.ref_alt)
        position=np.array(frame.from_ned((p.x,p.y,p.z)))
        advanced=np.array(frame.from_ned((p.x+p.vx,p.y+p.vy,p.z+p.vz)))
        velocity=advanced-position
        self.history[i].append((stamp,position))
        self.prediction_errors.observe(i,stamp,position)
        self.trails[i].append(position)
        self.vehicles[i]=dict(position=position.tolist(),velocity=velocity.tolist(),
                              speed_mps=float(np.linalg.norm(velocity)),sample_time_s=stamp,
                              arrival_wall=time.monotonic())

    def control(self,msg):
        try:
            values=json.loads(msg.data)
            model=values.get('model',self.model)
            if model not in MODELS:
                raise ValueError('Unknown predictor')
            envelope_model=values.get('envelope_model',self.settings.get('envelope_model','symmetric'))
            if envelope_model not in ENVELOPE_MODELS:raise ValueError('Unknown envelope model')
            old=self.settings['layer_fractions']
            fractions=validate_layers((float(values.get('inner_percent',100*old[0]))/100,
                                        float(values.get('middle_percent',100*old[1]))/100,1.))
            if 'show_layers' in values:
                if not isinstance(values['show_layers'],bool):raise ValueError('Expected visibility boolean')
            if envelope_model!=self.settings.get('envelope_model','symmetric'):
                self.lateral_smoother.reset()
            self.model=model
            self.settings['envelope_model']=envelope_model
            self.settings['layer_fractions']=list(fractions)
            if 'show_layers' in values:
                self.settings['show_layers']=values['show_layers']
            if values.get('save_layers'):
                if self.settings_path is None:raise ValueError('No settings file configured')
                saved=json.loads(self.settings_path.read_text())
                for key in ('layer_fractions','show_layers'):
                    saved[key]=self.settings.get(key,True)
                self.settings_path.write_text(json.dumps(saved,indent=2)+'\n')
                self.control_status='Layer defaults saved.'
        except OSError as error:
            self.control_status=f'Could not save layer defaults: {error}'
        except (ValueError,KeyError,TypeError):
            self.get_logger().warning('Ignored invalid dashboard controls.')

    def race_metrics(self,msg):
        try:
            self.race=json.loads(msg.data);self.race_arrival=time.monotonic()
        except ValueError:
            pass

    def on_lifecycle(self,msg):
        try:self.lifecycle=json.loads(msg.data)
        except ValueError:pass

    def observation(self):
        now=time.monotonic()
        if self.clock is None:
            return None,'Waiting for simulation clock'
        if now-self.clock_advanced > 1.5:
            return None,'Simulation clock not advancing'
        if any(v is None for v in self.vehicles):
            return None,'Waiting for both valid PX4 estimators'
        for v in self.vehicles:
            age=self.clock-v['sample_time_s']
            if not -.1 <= age <= .3 or now-v['arrival_wall'] > 1.:
                return None,'Vehicle telemetry stale or clock misaligned'
        if abs(self.vehicles[0]['sample_time_s']-self.vehicles[1]['sample_time_s']) > .1:
            return None,'Vehicle sample timestamps misaligned'
        stamp=max(v['sample_time_s'] for v in self.vehicles)
        s=self.settings
        states=[]
        for history in self.history:
            times=np.array([t for t,p in history])
            positions=np.array([p for t,p in history])
            state=state_from_history(times,positions,stamp,s['history_s'],s['max_gap_s'])
            if state is None:
                return None,'Collecting causal history after start/reset/gap'
            states.append(state)
        return (stamp,states),'Live'

    def update(self):
        observed,reason=self.observation()
        payload=dict(status='LIVE' if observed else 'WAITING',reason=reason,
                     simulation_time_s=self.clock,model=self.model,vehicles=[],
                     settings=self.settings,control_status=self.control_status,lifecycle=self.lifecycle)
        payload['source']=self.source
        if self.source=='replay':
            payload['status']='REPLAY' if observed else 'WAITING'
            payload['replay']=self.replay_state
        now=time.monotonic()
        for i,v in enumerate(self.vehicles):
            value=dict(v) if v else {}
            value.pop('arrival_wall',None)
            value['state']='Fresh' if observed else reason
            status=self.statuses[i]
            if status and now-status[1] < 1.:
                message=status[0]
                modes={message.NAVIGATION_STATE_OFFBOARD:'Offboard',
                       message.NAVIGATION_STATE_AUTO_LAND:'Auto land',
                       message.NAVIGATION_STATE_POSCTL:'Position'}
                value.update(mode=modes.get(message.nav_state,f'Mode {message.nav_state}'),
                             armed=message.arming_state==message.ARMING_STATE_ARMED)
            payload['vehicles'].append(value)
            if self.source=='replay':value.update(mode='Recorded position · reconstructed heading')
        payload['connections']=(
            f'Application: {self.lifecycle.get("message","Waiting for launcher")}\n'
            f'Logs: {self.lifecycle.get("log_directory","external launcher")}\n'+
            '\n'.join(f'{name}: {state}' for name,state in self.lifecycle.get('workers',{}).items())+'\n\n'+
            f'Simulation clock: {self.clock if self.clock is not None else "unavailable"} s\n'
            f'Clock last advanced: {now-self.clock_advanced:.2f} s ago\n'
            f'Observation status: {reason}\n\n'
            'PX4 position sources:\n'+
            '\n'.join(topic(f'/vehicle_{i}/fmu/out/vehicle_local_position',VehicleLocalPosition) for i in (1,2))+
            '\n\nRisk: causal 0.5 s history; CV/CA/CT; 2 s forecast\n'
            'Frames: each estimator origin converted to common Gazebo world\n'
            'Missing or stale data suppresses risk output.')
        if self.source=='replay':
            payload['connections']=(
                f'Recorded source: {self.recording.folder}\n'
                'PX4, DDS Agent, heartbeat and aircraft physics: NOT RUNNING\n'
                'Camera: fresh OGRE rendering; XYZ from recording; motion-derived yaw, level roll/pitch\n'
                f'Replay state: {self.replay_state}\n'
                f'Observation: {reason}\n'
                'Risk uses only causal recorded position history. No flight commands or plan inputs.\n'
                f'Application: {self.lifecycle.get("message","Starting replay")}\n'
                f'Logs: {self.lifecycle.get("log_directory","—")}')
        payload['race_text']=self.format_race()
        track=Markers('dashboard_world',self.get_clock().now().to_msg())
        comparison=Markers('dashboard_envelopes',self.get_clock().now().to_msg())
        flat=self.route.copy();flat[:,2]=-.1 # Keep the background below the coloured trails.
        # Display-only band around guide points, not surveyed road boundaries.
        track.line(flat, (.3,.4,.55,.65),15.)
        if observed:
            stamp,states=observed;s=self.settings
            self.prediction_errors.issue(stamp,states)
            risk=pair_risk(states,self.offsets,self.model,s['pair_clearance_m'],
                           s['response_s'],s['uncertainty_growth_mps'])
            envelope=selected_envelope(states,self.offsets,self.model,s,self.lateral_smoother,stamp)
            payload.update(risk=risk,envelope=envelope,
                           observation_time_s=stamp,separation_m=float(np.linalg.norm(states[1][0]-states[0][0])))
            payload['ct_turn_rates_rad_s']=[coordinated_turn_rate(state) for state in states]
            payload['ct_speed_floor_mps']=CT_SPEED_FLOOR_MPS
            lines=[f'{self.model} · sample {stamp:.3f} s',
                   f'Envelope: {envelope["model"]} (experimental pair boundary)',
                   f'Closing speed: {risk["closing_speed_mps"]:.2f} m/s',
                   f'CV future CPA: {risk["cv_cpa"]["dcpa"]:.2f} m @ {risk["cv_cpa"]["tcpa"]:.2f} s',
                   f'Fixed min clearance: {risk["fixed"]["minimum_clearance_m"]:.2f} m',
                   f'Dynamic min clearance: {risk["dynamic"]["minimum_clearance_m"]:.2f} m',
                   f'Pair base semi-axes: {s["pair_axes_m"]} m',
                   f'Response allowance: {s["response_s"]} s (experimental)',
                   f'Uncertainty growth: {s["uncertainty_growth_mps"]} m/s (uncalibrated)']
            if self.model == 'CT':
                lines.append('CT: constant horizontal speed/turn rate; vertical CV')
                for i,state in enumerate(states):
                    fallback=np.linalg.norm(state[1][:2]) < CT_SPEED_FLOOR_MPS
                    lines.append(f'Vehicle {i+1} turn: {math.degrees(coordinated_turn_rate(state)):.2f} deg/s'
                                 + (' (low-speed CV fallback)' if fallback else ''))
            if envelope['model']=='directional':
                lines.append(f'Own-motion allowances: forward {s.get("forward_time_s",.5)} s / rear {s.get("rear_time_s",.1)} s')
                lines.extend([f'Lateral look-ahead: {envelope["lateral_lookahead_s"]} s',
                    f'Left/right uncertainty allowance: {envelope["lateral_uncertainty_m"]} m (uncalibrated)',
                    f'Lateral release: {envelope["lateral_release_s"]} s; expansion immediate',
                    f'Raw boundary entry: {number(envelope["raw_first_entry_s"])}'])
            for i,vehicle in enumerate(envelope['per_vehicle']):
                xyz=states[i][0].copy();xyz[2]=.2
                heading=vehicle['heading_rad'];axes=np.array(vehicle['issue_semi_axes_m'])
                trail=np.array(self.trails[i]);trail[:,2]=0.
                track.line(trail[::max(1,len(trail)//1500)],COLORS[i],1.3)
                track.add(Marker.ARROW,xyz,COLORS[i],(3,1,1),heading)
                path=predict(states[i],self.offsets,self.model);path[:,2]=.5
                track.line(path,(1.,1.,1.,1.),1.4)
                boundary_color=(1.,.2,.3,1.) if vehicle['first_entry_s'] is not None else COLORS[i]
                track.envelope((*xyz[:2],0.),vehicle,heading,s['layer_fractions'],
                               s.get('show_layers',True),boundary_color,.3)
                centre=((-14. if i==0 else 14.),0.,0.)
                comparison.envelope(centre,vehicle,math.pi/2,s['layer_fractions'],
                                    s.get('show_layers',True),boundary_color,.055)
                comparison.vehicle(centre,math.pi/2,COLORS[i])
                comparison.text(f'VEHICLE {i+1}',(centre[0],10.),.8,COLORS[i])
                size_text=f'L/W/Z: {axes[0]:.2f} / {axes[1]:.2f} / {axes[2]:.2f} m'
                if vehicle.get('shape')=='directional':
                    e=vehicle['issue_extents_m']
                    size_text=f'Front/rear: {e[0]:.2f}/{e[1]:.2f} m | Left/right: {e[2]:.2f}/{e[3]:.2f} m'
                comparison.text(
                    size_text+'\n'+
                    f'Entry: {number(vehicle["first_entry_s"])} | region {vehicle["current_layer"] or "outside"}',
                    (centre[0],-10.),.6)
                lines.extend([f'\nVEHICLE {i+1}',
                              ('Max directional extents L/W/Z: ' if vehicle.get('shape')=='directional' else 'Issue semi-axes L/W/Z: ')+
                              ' / '.join(f'{x:.2f}' for x in vehicle['issue_semi_axes_m'])+' m',
                              f'Normalized clearance: {vehicle["minimum_normalized_clearance"]:.3f}'])
                if vehicle.get('shape')=='directional':
                    e=vehicle['issue_extents_m']
                    lines.extend([f'Front / rear: {e[0]:.2f} / {e[1]:.2f} m',
                                  f'Left / right: {e[2]:.2f} / {e[3]:.2f} m',
                                  f'Retained left/right margin: {vehicle["lateral_retained_margin_m"]} m',
                                  'Motion frame from telemetry; roll/pitch/body yaw are not used.'])
                for layer in vehicle['layers']:
                    lines.append(
                        f'L{layer["layer"]} {100*layer["inner_fraction"]:.0f}–{100*layer["outer_fraction"]:.0f}%: '
                        f'entry ≤ boundary {number(layer["first_entry_s"])}; '
                        f'region occupancy {layer["region_duration_s"]:.2f} s')
            payload['risk_text']='\n'.join(lines)
        else:
            self.lateral_smoother.reset()
            comparison.text(reason,(0,0),.8)
        if now-self.last_error_report >= 1.:
            self.error_rows=self.prediction_errors.report()
            self.last_error_report=now
        payload['prediction_errors']=self.error_rows
        payload['prediction_text']=(
            'CV / CA / CT — issued forecasts vs later observations\n'
            'Euclidean position errors; all models share causal inputs.\n'
            'No future samples enter prediction. Not independent ground truth.\n\n'
            'MODEL  VEH  HORIZON    N     RMSE      P95      MAX\n'+
            '\n'.join(f'{r["model"]:5}  {r["vehicle"]:3}  {r["horizon_s"]:5.1f}s  {r["count"]:5}  '
                      f'{r["rmse_m"]:7.2f}  {r["p95_m"]:7.2f}  {r["maximum_m"]:7.2f}'
                      for r in self.error_rows)+
            '\n\nErrors in metres. Statistics restart after estimator/clock reset.\n'
            f'Matches discarded due to missing observations: {self.prediction_errors.dropped}')
        if self.source=='replay':
            payload['prediction_text']=payload['prediction_text'].replace(
                'later PX4 observations','later recorded observations').replace(
                'estimator/clock reset','seek / replay restart')
        self.track_pub.publish(track.message());self.envelope_pub.publish(comparison.message())
        self.state_pub.publish(String(data=json.dumps(payload,allow_nan=False)))

    def format_race(self):
        if self.race is None:
            return 'Waiting for race-controller progress feed.\nStart the race using the updated launcher.'
        r=self.race
        def value(obj,key):
            v=obj.get(key)
            return f'{v:.2f}' if isinstance(v,(int,float)) else '—'
        lines=[f'Controller sample: {value(r,"time_s")} s',
               f'Feed age: {time.monotonic()-self.race_arrival:.2f} s',
               f'Minimum measured separation: {value(r,"minimum_separation_m")} m',
               f'Measured along-track gap: {value(r,"gap_m")} m',
               'Live sampled metrics; final log analysis remains authoritative.']
        for v in r.get('vehicles',[]):
            lines.extend(['',f'VEHICLE {v["number"]} · {v["phase"]}',
                          f'Lap elapsed: {value(v,"lap_elapsed_s")} s',
                          f'Current reference error: {value(v,"reference_error_m")} m',
                          f'Maximum reference error: {value(v,"maximum_reference_error_m")} m',
                          f'Maximum cross-track error: {value(v,"max_cross_track_m")} m',
                          f'Minimum interior speed: {value(v,"minimum_interior_speed_mps")} m/s',
                          f'Waypoint checks: {v.get("waypoints_passed")} / {v.get("waypoints_total")}',
                          f'Lap complete: {v.get("lap_completed")}'])
        return '\n'.join(lines)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--settings',type=Path,default=ROOT/'simulation/replay/risk_view.json')
    parser.add_argument('--race',type=Path,help='Observe this recorded race instead of live PX4')
    args=parser.parse_args()
    # Stop Python callbacks before invalidating their ROS publishers.
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    def stop(signum,frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    if args.race:
        from dashboard_replay_observer import ReplayObserver
        node=ReplayObserver(json.loads(args.settings.read_text()),args.settings,args.race)
    else:
        node=LiveObserver(json.loads(args.settings.read_text()),args.settings)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    main()
