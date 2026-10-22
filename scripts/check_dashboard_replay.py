#!/usr/bin/env python3
"""Opt-in integration check: pause/seek/restart local replay; never send PX4 commands."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time
import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import Image
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from dashboard_replay import Recording


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--video-domain',type=int,default=42)
    args=p.parse_args()
    rclpy.init(args=[]);node=rclpy.create_node('dashboard_replay_probe')
    context=Context();context.init(args=[],domain_id=args.video_domain)
    images=rclpy.create_node('dashboard_replay_probe_images',context=context)
    executor=SingleThreadedExecutor(context=context);executor.add_node(images)
    state=[None];timeline=[None];frame=[None];poses={}
    controls=node.create_publisher(String,'/airspeeder/dashboard/control',10)
    def dashboard(msg):state[0]=json.loads(msg.data)
    def replay(msg):timeline[0]=json.loads(msg.data)
    def image(msg):frame[0]=hashlib.sha256(bytes(msg.data)).hexdigest()
    subscriptions=[
        node.create_subscription(String,'/airspeeder/dashboard/state',dashboard,10),
        node.create_subscription(String,'/airspeeder/replay/state',replay,10),
        images.create_subscription(Image,'/airspeeder/camera/vehicle_1/image',image,qos_profile_sensor_data)]
    gz=GzNode()
    def pose(msg):
        for value in msg.pose:
            if value.name in ('x500_0','x500_1'):
                poses[value.name]=[value.position.x,value.position.y,value.position.z]
    gz.subscribe(Pose_V,'/world/bend_px4/pose/info',pose)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.005);rclpy.spin_once(node,timeout_sec=0.)
    def wait(predicate,seconds=8):
        end=time.monotonic()+seconds
        while not predicate() and time.monotonic()<end:spin(.02)
        if not predicate():raise AssertionError('Replay integration wait timed out')
    def send(**values):controls.publish(String(data=json.dumps(values)))
    try:
        wait(lambda:state[0] and timeline[0])
        assert state[0]['source']=='replay'
        recording=Recording(Path(state[0]['lifecycle']['recording']),state[0]['settings'])
        send(camera_index=0,replay_paused=True)
        wait(lambda:timeline[0]['paused'])
        wait(lambda:frame[0] and len(poses)==2)
        spin(.7)
        paused_time=timeline[0]['time_s'];before=frame[0]
        spin(.3);assert timeline[0]['time_s']==paused_time
        def pose_errors():
            stamp=timeline[0]['time_s'];errors=[]
            for i,(times,positions) in enumerate(recording.streams):
                expected=[np.interp(stamp,times,positions[:,axis]) for axis in range(3)]
                errors.append(float(np.linalg.norm(np.array(poses[f'x500_{i}'])-expected)))
            assert max(errors)<1e-5,errors
            return errors
        paused_errors=pose_errors()
        generation=timeline[0]['generation']
        target=(recording.start+recording.end)/2.
        send(replay_seek_s=target)
        wait(lambda:timeline[0]['generation']>generation and abs(timeline[0]['time_s']-target)<.01)
        spin(.8)
        seek_errors=pose_errors()
        assert frame[0]!=before,'Fresh renderer did not change the image after seek'
        assert state[0]['risk'] and state[0]['status']=='REPLAY'
        send(model='CA')
        wait(lambda:state[0]['model']=='CA' and state[0].get('risk'))
        send(model='CT')
        wait(lambda:state[0]['model']=='CT' and state[0].get('risk'))
        assert len(state[0]['ct_turn_rates_rad_s'])==2
        assert np.isfinite(state[0]['ct_turn_rates_rad_s']).all()
        send(envelope_model='symmetric')
        wait(lambda:state[0].get('envelope',{}).get('model')=='symmetric')
        send(envelope_model='directional')
        wait(lambda:state[0].get('envelope',{}).get('model')=='directional')
        for shape in state[0]['envelope']['per_vehicle']:
            extents=shape['issue_extents_m']
            assert len(extents)==6 and np.isfinite(extents).all()
            assert all(x>0 for x in extents)
        assert state[0]['envelope']['lateral_smoothing_active']
        assert state[0]['envelope']['lateral_lookahead_s']==state[0]['settings']['lateral_time_s']
        for shape in state[0]['envelope']['per_vehicle']:
            assert all(a>=b-1e-9 for a,b in zip(shape['issue_extents_m'],shape['raw_issue_extents_m']))
        send(replay_paused=False)
        wait(lambda:len(state[0].get('prediction_errors',[]))==24,seconds=15)
        assert {row['model'] for row in state[0]['prediction_errors']}=={'CV','CA','CT'}
        generation=timeline[0]['generation']
        send(replay_seek_s=recording.end-.2)
        wait(lambda:timeline[0]['generation']>generation)
        send(replay_paused=False)
        wait(lambda:timeline[0]['paused'] and timeline[0]['time_s']>=recording.end-1e-6)
        send(replay_restart=True,model='CV')
        wait(lambda:not timeline[0]['paused'] and timeline[0]['time_s']<recording.start+2.)
        result=subprocess.run(['pgrep','-af',
            '[/]build/px4_sitl_default/bin/px4|[M]icroXRCEAgent|[d]ashboard_heartbeat.py|[s]cripts/px4_bend_race.py'],
            capture_output=True,text=True)
        assert result.returncode==1,result.stdout
        report=dict(recording=str(recording.folder),pause_clock_frozen=True,
                    recorded_pose_errors_m=paused_errors,seek_pose_errors_m=seek_errors,
                    image_changed_after_seek=True,auto_pause_at_end=True,restart_passed=True,
                    ca_risk_passed=True,ct_risk_passed=True,prediction_error_rows=24,
                    flight_processes_absent=True,directional_envelope_passed=True,
                    symmetric_switch_passed=True)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    finally:
        executor.shutdown();images.destroy_node();context.shutdown()
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
