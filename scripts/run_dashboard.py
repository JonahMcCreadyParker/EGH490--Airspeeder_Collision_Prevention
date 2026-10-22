#!/usr/bin/env python3
"""Single-window race app; --attach retains observer-only operation."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from px4_msgs.msg import VehicleStatus
from dashboard_simulation import SimulationStack

from bend_lap_geometry import load_lap
from race_replay_view import ROOT, rviz_config


def prepare(*,build_binaries=True,camera_width=640,camera_height=360,camera_rate=30.):
    build=ROOT/'build/airspeeder_dashboard'
    if build_binaries:
        subprocess.run(['cmake','-S',str(ROOT/'dashboard'),'-B',str(build),
                        '-DCMAKE_BUILD_TYPE=RelWithDebInfo'],check=True,stdout=subprocess.DEVNULL)
        subprocess.run(['cmake','--build',str(build),'-j','4'],check=True)
    source=Path.home()/'development/PX4-Autopilot/src/modules/simulation/gz_bridge/server.config'
    tree=ET.parse(source)
    plugins=tree.getroot().find('plugins')
    sensors=next(p for p in plugins if p.get('name')=='gz::sim::systems::Sensors')
    sensors.find('render_engine').text='ogre'
    camera=ET.SubElement(plugins,'plugin',dict(entity_name='*',entity_type='world',
                  filename=str(build/'libDashboardCameras.so'),name='airspeeder::DashboardCameras'))
    for name,value in (('image_width',camera_width),('image_height',camera_height),('update_rate',camera_rate)):
        ET.SubElement(camera,name).text=str(value)
    tree.write(build/'dashboard_server.config',encoding='utf-8',xml_declaration=True)
    return build


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--build-only',action='store_true')
    parser.add_argument('--attach',action='store_true',help='Monitor an externally launched simulation without owning it')
    parser.add_argument('--mode',choices=('replay','live'),default='replay',help='Default: recorded race with fresh Gazebo rendering')
    parser.add_argument('--race',type=Path,help='Completed race folder; default is the latest completed recording')
    parser.add_argument('--settings',type=Path,default=ROOT/'simulation/replay/risk_view.json')
    parser.add_argument('--screenshot',type=Path,help='Save the GUI after startup and exit (render check)')
    parser.add_argument('--skip-build',action='store_true',help='Use prepared binaries; avoid compilation during a live flight')
    parser.add_argument('--camera-width',type=int,default=640,help='Gazebo source image width (default: 640)')
    parser.add_argument('--camera-height',type=int,default=360,help='Gazebo source image height (default: 360)')
    parser.add_argument('--camera-rate',type=float,default=30.,help='Requested camera frames per simulation second (default: 30)')
    parser.add_argument('--video-domain',type=int,default=42,help='Separate ROS domain for camera images (default: 42)')
    args=parser.parse_args()
    if args.attach and args.mode!='live':parser.error('--attach requires --mode live')
    if args.race and args.mode!='replay':parser.error('--race requires --mode replay')
    if not (16<=args.camera_width<=3840 and 16<=args.camera_height<=2160 and 1<=args.camera_rate<=60):
        parser.error('Camera width/height must be 16–3840 / 16–2160, and rate must be 1–60 Hz.')
    if not 0<=args.video_domain<=232 or args.video_domain==int(os.environ.get('ROS_DOMAIN_ID','0')):
        parser.error('--video-domain must be 0–232 and different from the flight ROS_DOMAIN_ID.')
    lock=None
    if not args.build_only:
        lock_path=Path.home()/'.ros/airspeeder/dashboard.lock'
        lock_path.parent.mkdir(parents=True,exist_ok=True)
        lock=lock_path.open('a')
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error('Race Observatory is already running; use its existing window.')
    build=ROOT/'build/airspeeder_dashboard'
    if args.skip_build and not (build/'airspeeder_dashboard').is_file():
        parser.error('Build once using ./run_dashboard.sh --build-only first.')
    build=prepare(build_binaries=not args.skip_build,camera_width=args.camera_width,
                  camera_height=args.camera_height,camera_rate=args.camera_rate)
    if args.build_only:
        print('Dashboard ready. Run ./run_dashboard.sh for recorded replay, or add --mode live for SITL.')
        return
    recording=None
    if args.mode=='replay':
        from dashboard_replay import Recording, ReplayStack, prepare_renderer
        try:
            recording=Recording(args.race,json.loads(args.settings.read_text()))
        except (ValueError,OSError,KeyError) as error:
            parser.error(f'Cannot load recorded race: {error}')
    import numpy as np
    import yaml
    route=np.array(load_lap(ROOT/'simulation/routes/bend_lap_path_raw.csv'))
    centre=(route.min(axis=0)+route.max(axis=0))/2
    span=route.max(axis=0)-route.min(axis=0)
    framing=route[:,:2]
    if recording is not None:
        framing=np.concatenate([framing,*[p[:,:2] for t,p in recording.streams]])
    track_bounds=[*framing.min(axis=0),*framing.max(axis=0)]
    configs=[
        rviz_config('dashboard_world','/airspeeder/dashboard/track',centre,
                    min(550/(span[0]+40),300/(span[1]+40)),'Track',0),
        rviz_config('dashboard_envelopes','/airspeeder/dashboard/envelopes',(0,0),
                    11.,'Envelopes',0)]
    with tempfile.TemporaryDirectory(prefix='airspeeder_dashboard_') as folder:
        paths=[]
        for i,config in enumerate(configs):
            path=Path(folder)/f'view_{i}.rviz'
            path.write_text(yaml.safe_dump(config,sort_keys=False));paths.append(str(path))
        processes=[]
        rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
        def interrupted(*_):raise KeyboardInterrupt
        signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
        selector=Node('airspeeder_camera_selector')
        if recording is not None:
            world,config=prepare_renderer(build,folder,recording)
            stack=ReplayStack(ROOT,world,config,recording)
        else:stack=None if args.attach else SimulationStack(ROOT)
        shutdown_requested=[False]
        lifecycle=selector.create_publisher(String,'/airspeeder/dashboard/lifecycle',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        status_subscriptions=[]
        if stack is not None and recording is None:
            version=getattr(VehicleStatus,'MESSAGE_VERSION',0)
            suffix=f'_v{version}' if version else ''
            for i in range(2):
                status_subscriptions.append(selector.create_subscription(VehicleStatus,
                    f'/vehicle_{i+1}/fmu/out/vehicle_status{suffix}',
                    lambda msg,n=i:stack.vehicle_status(n,msg),qos_profile_sensor_data))
        bridge=[None]
        replay_command=selector.create_publisher(String,'/airspeeder/replay/command',10)
        if recording is not None:
            def replay_state(msg):
                try:stack.replay_state=json.loads(msg.data)
                except ValueError:pass
            replay_subscription=selector.create_subscription(String,'/airspeeder/replay/state',replay_state,10)
        selected=[None]
        def select_camera(index):
            if type(index) is not int or index not in (0,1,2) or index==selected[0]:return
            previous=bridge[0]
            if previous is not None:
                previous.terminate()
                try:previous.wait(timeout=3)
                except subprocess.TimeoutExpired:previous.kill();previous.wait()
            name=('vehicle_1','vehicle_2','external')[index]
            # Launch the actual executable: terminating a ros2-run wrapper can
            # leave its image_bridge child alive and accumulate camera streams.
            bridge[0]=subprocess.Popen(['/opt/ros/jazzy/lib/ros_gz_image/image_bridge',
                f'/airspeeder/camera/{name}/image','--ros-args','-p','qos:=sensor_data'],
                env=dict(os.environ,ROS_DOMAIN_ID=str(args.video_domain)))
            selected[0]=index
        def control(msg):
            try:
                values=json.loads(msg.data)
                if 'camera_index' in values:select_camera(values['camera_index'])
                if recording is not None:
                    if isinstance(values.get('replay_paused'),bool):
                        replay_command.publish(String(data='pause' if values['replay_paused'] else 'play'))
                    if values.get('replay_restart') is True:replay_command.publish(String(data='restart'))
                    seek=values.get('replay_seek_s')
                    if type(seek) in (int,float) and recording.start-1e-6<=seek<=recording.end+1e-6:
                        seek=max(recording.start,min(recording.end,seek))
                        replay_command.publish(String(data=f'seek:{seek:.9f}'))
                if values.get('action')=='shutdown' and stack is not None:
                    shutdown_requested[0]=True;stack.begin_shutdown()
            except (ValueError,TypeError):pass
        subscription=selector.create_subscription(String,'/airspeeder/dashboard/control',control,10)
        try:
            backend=['/usr/bin/python3',str(ROOT/'scripts/dashboard_backend.py'),'--settings',str(args.settings)]
            if recording is not None:backend+=['--race',str(recording.folder)]
            processes.append(subprocess.Popen(backend))
            select_camera(0)
            env=dict(os.environ)
            env['AIRSPEEDER_VIDEO_DOMAIN']=str(args.video_domain)
            env['AIRSPEEDER_DASHBOARD_MODE']=args.mode
            env['AIRSPEEDER_TRACK_BOUNDS']=json.dumps(track_bounds)
            env.pop('AIRSPEEDER_GUI_OWNS_SIM',None)
            if stack is not None:env['AIRSPEEDER_GUI_OWNS_SIM']='1'
            if args.screenshot:
                env['AIRSPEEDER_GUI_SCREENSHOT']=str(args.screenshot.resolve())
            ui=subprocess.Popen([str(build/'airspeeder_dashboard'),*paths],env=env)
            processes.append(ui)
            if stack is not None:stack.start()
            while ui.poll() is None:
                rclpy.spin_once(selector,timeout_sec=.1)
                if stack is not None:
                    stack.tick()
                    lifecycle.publish(String(data=json.dumps(stack.state())))
                    if shutdown_requested[0] and stack.shutdown_complete:ui.terminate()
                else:
                    lifecycle.publish(String(data=json.dumps(dict(
                        stage='attached',message='Monitoring external simulation · closing this viewer leaves it running'))))
            if ui.returncode:
                raise SystemExit(ui.returncode)
        except (KeyboardInterrupt,ExternalShutdownException):
            pass
        finally:
            # Keep clock, PX4 and the heartbeat alive while the existing race
            # controller's interrupt path lands its owned aircraft.
            signal.signal(signal.SIGINT,signal.SIG_IGN)
            signal.signal(signal.SIGTERM,signal.SIG_IGN)
            if stack is not None and not stack.shutdown_complete:
                stack.begin_shutdown()
                while not stack.shutdown_complete:
                    rclpy.spin_once(selector,timeout_sec=.1)
                    stack.tick()
                    lifecycle.publish(String(data=json.dumps(stack.state())))
            if bridge[0] is not None:processes.append(bridge[0])
            for process in processes:
                if process.poll() is None:process.terminate()
            for process in processes:
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:process.kill();process.wait()
            selector.destroy_node()
            if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    main()
