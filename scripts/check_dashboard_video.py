#!/usr/bin/env python3
"""Read-only wall/simulation-rate measurement of an already selected camera."""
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
from rosgraph_msgs.msg import Clock


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=30.)
    parser.add_argument('--camera',choices=('vehicle_1','vehicle_2','external'),default='vehicle_1')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--video-domain',type=int,default=42)
    args=parser.parse_args()
    if not args.seconds>0:parser.error('--seconds must be positive')
    rclpy.init(args=[])
    node=rclpy.create_node('airspeeder_video_rate_probe')
    video_context=Context()
    video_context.init(args=[],domain_id=args.video_domain)
    video_node=rclpy.create_node('airspeeder_video_rate_images',context=video_context)
    video_executor=SingleThreadedExecutor(context=video_context)
    video_executor.add_node(video_node)
    frames=[];clocks=[]
    def image(msg):
        frames.append((time.monotonic(),msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                       msg.width,msg.height))
    def clock(msg):
        clocks.append((time.monotonic(),msg.clock.sec+msg.clock.nanosec/1e9))
    subscriptions=[
        video_node.create_subscription(Image,f'/airspeeder/camera/{args.camera}/image',image,qos_profile_sensor_data),
        node.create_subscription(Clock,'/clock',clock,qos_profile_sensor_data)]
    try:
        end=time.monotonic()+args.seconds
        while time.monotonic()<end:
            video_executor.spin_once(timeout_sec=.01)
            rclpy.spin_once(node,timeout_sec=0.)
        if len(frames)<2 or len(clocks)<2:
            raise SystemExit('Insufficient camera/clock samples; start the dashboard and select this camera.')
        wall=np.array([f[0] for f in frames]);source=np.array([f[1] for f in frames])
        gaps=np.diff(wall)*1000.
        duration=wall[-1]-wall[0]
        report=dict(camera=args.camera,frames=len(frames),wall_duration_s=duration,
                    received_fps=(len(frames)-1)/duration,
                    source_fps=(len(frames)-1)/(source[-1]-source[0]),
                    simulation_real_time_factor=(clocks[-1][1]-clocks[0][1])/(clocks[-1][0]-clocks[0][0]),
                    image_sizes=sorted({(f[2],f[3]) for f in frames}),
                    frame_interval_p50_ms=float(np.percentile(gaps,50)),
                    frame_interval_p95_ms=float(np.percentile(gaps,95)),
                    maximum_frame_gap_ms=float(gaps.max()),
                    nonincreasing_source_timestamps=int(np.count_nonzero(np.diff(source)<=0)),
                    note='ROS callback delivery measurement, not a measurement of GUI paint FPS.')
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    finally:
        video_executor.shutdown();video_node.destroy_node();video_context.shutdown()
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
