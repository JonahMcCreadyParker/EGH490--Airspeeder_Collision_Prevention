#!/usr/bin/env python3
"""Opt-in read-only integration probe for an already running dashboard/race."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    rclpy.init(args=[])
    node=rclpy.create_node('airspeeder_dashboard_integration_probe')
    control=node.create_publisher(String,'/airspeeder/dashboard/control',10)
    latest=[None];frames={};counts=[0,0,0]
    subscriptions=[]
    def state(msg):
        latest[0]=json.loads(msg.data)
    subscriptions.append(node.create_subscription(String,'/airspeeder/dashboard/state',state,10))
    def image(msg,i):
        counts[i]+=1
        if i not in frames:
            a=np.frombuffer(msg.data,dtype=np.uint8)
            frames[i]=dict(width=msg.width,height=msg.height,encoding=msg.encoding,
                           sample_s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                           pixel_std=float(a.std()))
    for i,name in enumerate(('vehicle_1','vehicle_2','external')):
        subscriptions.append(node.create_subscription(Image,f'/airspeeder/camera/{name}/image',
                             lambda msg,n=i:image(msg,n),qos_profile_sensor_data))
    try:
        # Discovery first; then switch the same selector used by the GUI.
        end=time.monotonic()+2
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        for i in range(3):
            control.publish(String(data=json.dumps(dict(camera_index=i))))
            end=time.monotonic()+8
            while time.monotonic()<end and counts[i]<3:
                rclpy.spin_once(node,timeout_sec=.05)
        report=dict(cameras=frames,frame_counts=counts,
                    observer_status=latest[0].get('status') if latest[0] else None,
                    risk_available=bool(latest[0] and latest[0].get('risk')),
                    prediction_error_rows=len(latest[0].get('prediction_errors',[])) if latest[0] else 0)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
        if len(frames)!=3 or any(v['pixel_std']<=0 for v in frames.values()) or not report['risk_available']:
            raise SystemExit('Integration evidence incomplete; inspect report.')
    finally:
        control.publish(String(data=json.dumps(dict(camera_index=0))))
        # Allow the reliable control sample to be sent before teardown.
        rclpy.spin_once(node,timeout_sec=.1)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
