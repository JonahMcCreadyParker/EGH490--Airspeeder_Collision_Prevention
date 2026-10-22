"""Recorded research input and render-only Gazebo preparation. No PX4 writes."""
import copy
import csv
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
from dashboard_simulation import SimulationStack
from race_replay_view import find_recording, ROOT
from replay_risk_baseline import load
from risk_baseline import state_from_history


class Recording:
    def __init__(self,folder,settings):
        self.folder,self.paths=find_recording(folder)
        self.streams=[load(path) for path in self.paths]
        self.settings=settings
        self.start=max(t[0] for t,p in self.streams)+settings['history_s']
        self.end=min(t[-1] for t,p in self.streams)-2.
        if self.end<=self.start:raise ValueError('Recording has no shared lap interval with forecast history/horizon.')
        self.summary=json.loads((self.folder/'summary.json').read_text())
        self.vehicle_summaries=[json.loads((path.parent/'summary.json').read_text())
                                if (path.parent/'summary.json').is_file() else {} for path in self.paths]
        # Final recording context for the Race tab only; never prediction inputs.
        for path,summary in zip(self.paths,self.vehicle_summaries):
            waypoints=path.parent/'waypoints.json'
            if waypoints.is_file():
                w=json.loads(waypoints.read_text())
                summary['waypoint_checks']=f'{w["passed"]} / {w["total"]}'
            flight=path.parent/'flight.csv'
            if flight.is_file():
                with flight.open() as stream:lap=[r for r in csv.DictReader(stream) if r.get('phase')=='LAP']
                required={'sim_time_s','reference_error_m','phase_distance_m','measured_horizontal_speed_mps'}
                if lap and all(required<=row.keys() for row in lap):
                    summary['sampled_lap_duration_s']=float(lap[-1]['sim_time_s'])-float(lap[0]['sim_time_s'])
                    summary['lap_maximum_reference_error_m']=max(float(r['reference_error_m']) for r in lap)
                    end=max(float(r['phase_distance_m']) for r in lap)
                    interior=[float(r['measured_horizontal_speed_mps']) for r in lap
                              if 120<float(r['phase_distance_m'])<end-120
                              and np.isfinite(float(r['measured_horizontal_speed_mps']))]
                    summary['lap_minimum_interior_speed_mps']=min(interior) if interior else None

    def states(self,stamp):
        if not self.start<=stamp<=self.end:return None
        values=[state_from_history(t,p,stamp,self.settings['history_s'],self.settings['max_gap_s'])
                for t,p in self.streams]
        return None if any(value is None for value in values) else values

    def render_rows(self,i):
        """Pose interpolation is visualization only; yaw uses past measured motion."""
        times,positions=self.streams[i]
        yaw=[];heading=0.
        for j,stamp in enumerate(times):
            k=max(0,int(np.searchsorted(times,stamp-.2)))
            dt=stamp-times[k]
            delta=positions[j]-positions[k]
            if dt>0 and np.linalg.norm(delta[:2])/dt>.5:
                heading=float(np.arctan2(delta[1],delta[0]))
            yaw.append(heading)
        return np.column_stack((times,positions,np.unwrap(yaw)))


def prepare_renderer(build,folder,recording):
    folder=Path(folder)
    world=ET.parse(ROOT/'simulation/worlds/bend_px4_race.sdf')
    element=world.getroot().find('world')
    # Preserve existing meshes, lighting, geographic alignment and world coordinates.
    # Aircraft retain only the existing visual geometry; no collisions, sensors,
    # inertia, motors, joints, estimator or physics plugins are copied.
    base=ET.parse(Path.home()/'development/PX4-Autopilot/Tools/simulation/gz/models/x500_base/model.sdf').getroot().find('model')
    for i in range(2):
        model=ET.SubElement(element,'model',name=f'x500_{i}')
        ET.SubElement(model,'static').text='true'
        for source in base.findall('link'):
            link=ET.SubElement(model,'link',name=source.get('name'))
            for child in source:
                if child.tag in ('pose','visual'):link.append(copy.deepcopy(child))
    world_path=folder/'replay_world.sdf'
    world.write(world_path,encoding='utf-8',xml_declaration=True)
    config=ET.parse(build/'dashboard_server.config')
    plugins=config.getroot().find('plugins')
    camera=copy.deepcopy(next(p for p in plugins if p.get('name')=='airspeeder::DashboardCameras'))
    for p in list(plugins):
        if p.get('name') not in ('gz::sim::systems::Sensors','gz::sim::systems::SceneBroadcaster'):
            plugins.remove(p)
    replay=ET.SubElement(plugins,'plugin',entity_name='*',entity_type='world',
                         filename=str(build/'libDashboardReplay.so'),name='airspeeder::DashboardReplay')
    for key,value in (('start',recording.start),('end',recording.end),('max_gap',recording.settings['max_gap_s'])):
        ET.SubElement(replay,key).text=str(value)
    for i in range(2):
        path=folder/f'poses_{i+1}.csv'
        np.savetxt(path,recording.render_rows(i),delimiter=',',header='time,x,y,z,yaw',comments='',fmt='%.12f')
        ET.SubElement(replay,f'poses_{i+1}').text=str(path)
    plugins.append(camera) # Replay poses update before camera-follow PreUpdate.
    config_path=folder/'replay_server.config'
    config.write(config_path,encoding='utf-8',xml_declaration=True)
    return world_path,config_path


class ReplayStack(SimulationStack):
    def __init__(self,workspace,world,config,recording,**kwargs):
        super().__init__(workspace,**kwargs)
        self.world,self.config,self.recording=world,config,recording
        self.replay_state=None
        self.message='Preparing recorded race rendering (no PX4 or dynamics)'

    def start(self):
        try:
            self.check_clean()
            self.run_dir.mkdir(parents=True)
            env=dict(os.environ,BEND_HEADLESS='1',BEND_DASHBOARD_CAMERAS='1',
                     BEND_REPLAY_WORLD=str(self.world),BEND_REPLAY_CONFIG=str(self.config))
            script=str(self.workspace/'run_px4_scenarios.sh')
            for name,role in (('Gazebo replay','gazebo-replay'),('Replay bridge','replay-clock')):
                log=(self.run_dir/(role+'.log')).open('w');self.logs[name]=log
                self.processes[name]=self.popen(['bash',script,'--worker',role],env=env,cwd=self.workspace,
                    stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            self.message='Starting recorded-race renderer; PX4, physics and DDS Agent are disabled'
        except Exception as error:
            self.failure=str(error);self.stage='failed';self.message=f'Could not start replay: {error}'
            if self.processes:self.begin_shutdown()

    def begin_shutdown(self):
        if self.stopping:return
        self.stopping=True;self.shutdown_time=self.now()
        self.stage='stopping';self.message='Stopping replay renderer'

    def safe_to_stop(self):return True

    def tick(self):
        if self.shutdown_complete:return
        if self.stopping:self.stop_workers();return
        if self.failure:return
        for name,p in self.processes.items():
            if p.poll() is not None:
                self.failure=f'{name} stopped ({p.returncode}); logs: {self.run_dir}'
                self.begin_shutdown();return
        if self.replay_state:
            r=self.replay_state
            self.stage='replay paused' if r['paused'] else 'replaying'
            if r['time_s']>=r['end_s']-1e-6:self.stage='replay complete'
            self.message=f'{self.stage.capitalize()} · {self.recording.folder.name} · fresh OGRE images · no PX4/physics'
        elif self.now()-self.start_time>60:
            self.failure='Replay timeline startup timed out';self.begin_shutdown()

    def state(self):
        return dict(super().state(),source='replay',recording=str(self.recording.folder))
