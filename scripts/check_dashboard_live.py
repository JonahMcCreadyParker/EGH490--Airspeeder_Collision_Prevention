#!/usr/bin/env python3
"""Opt-in read-only integration probe for an already running dashboard/race."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image
from std_msgs.msg import String


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--video-domain',type=int,default=42)
    args=parser.parse_args()
    rclpy.init(args=[])
    node=rclpy.create_node('airspeeder_dashboard_integration_probe')
    video_context=Context()
    video_context.init(args=[],domain_id=args.video_domain)
    video_node=rclpy.create_node('airspeeder_dashboard_integration_images',context=video_context)
    video_executor=SingleThreadedExecutor(context=video_context)
    video_executor.add_node(video_node)
    def spin():
        video_executor.spin_once(timeout_sec=.01)
        rclpy.spin_once(node,timeout_sec=0.)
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
        subscriptions.append(video_node.create_subscription(Image,f'/airspeeder/camera/{name}/image',
                             lambda msg,n=i:image(msg,n),qos_profile_sensor_data))
    try:
        # Discovery first; then switch the same selector used by the GUI.
        end=time.monotonic()+2
        while time.monotonic()<end:spin()
        for i in range(3):
            control.publish(String(data=json.dumps(dict(camera_index=i))))
            end=time.monotonic()+8
            while time.monotonic()<end and counts[i]<3:
                spin()
        report=dict(cameras=frames,frame_counts=counts,
                    video_domain=args.video_domain,
                    flight_domain_image_topics=[name for name,_ in node.get_topic_names_and_types()
                                                if name.startswith('/airspeeder/camera/') and name.endswith('/image')],
                    observer_status=latest[0].get('status') if latest[0] else None,
                    risk_available=bool(latest[0] and latest[0].get('risk')),
                    prediction_error_rows=len(latest[0].get('prediction_errors',[])) if latest[0] else 0)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
        if (len(frames)!=3 or any(v['pixel_std']<=0 for v in frames.values())
                or not report['risk_available'] or report['flight_domain_image_topics']):
            raise SystemExit('Integration evidence incomplete; inspect report.')
    finally:
        control.publish(String(data=json.dumps(dict(camera_index=0))))
        # Allow the reliable control sample to be sent before teardown.
        rclpy.spin_once(node,timeout_sec=.1)
        video_executor.shutdown();video_node.destroy_node();video_context.shutdown()
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
