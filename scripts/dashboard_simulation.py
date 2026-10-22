"""Own the dashboard's background SITL workers, never unrelated simulations."""
from datetime import datetime,timezone
import os
from pathlib import Path
import signal
import subprocess
import time


class SimulationStack:
    def __init__(self,workspace,popen=subprocess.Popen,clock=time.monotonic):
        self.workspace=Path(workspace)
        self.popen,self.now=popen,clock
        self.processes={}
        self.logs={}
        self.statuses={}
        self.stage='starting'
        self.message='Preparing the two-vehicle simulation'
        self.stopping=False
        self.shutdown_complete=False
        self.failure=None
        self.start_time=clock()
        self.shutdown_time=None
        self.run_dir=Path.home()/'.ros/airspeeder/dashboard_runs'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')

    def check_clean(self):
        for port in (8888,14550):
            result=subprocess.run(['ss','-H','-lun',f'sport = :{port}'],capture_output=True,text=True,check=True)
            if result.stdout.strip():
                raise RuntimeError(f'Port {port} is already in use. Stop the external simulation/QGC or use --attach.')
        result=subprocess.run(['pgrep','-f','[/]build/px4_sitl_default/bin/px4([[:space:]]|$)'],
                              capture_output=True,text=True)
        if result.returncode==0:
            raise RuntimeError('PX4 is already running. Stop it first, or use --attach to monitor it.')
        try:
            result=subprocess.run(['gz','service','-i','--service','/world/bend_px4/scene/info'],
                                  capture_output=True,text=True,timeout=3)
            if 'Service providers' in result.stdout:
                raise RuntimeError('Gazebo Bend is already running. Stop it first, or use --attach.')
        except subprocess.TimeoutExpired:
            pass

    def start(self):
        try:
            self.check_clean()
            self.run_dir.mkdir(parents=True)
            env=dict(os.environ,BEND_HEADLESS='1',BEND_DASHBOARD_CAMERAS='1')
            script=str(self.workspace/'run_px4_scenarios.sh')
            workers=[
                ('Agent',['bash',script,'--worker','agent']),
                ('Heartbeat',[str(Path.home()/'.venvs/px4-v1.16/bin/python'),
                              str(self.workspace/'scripts/dashboard_heartbeat.py')]),
                ('Gazebo',['bash',script,'--worker','gazebo-race']),
                ('Clock',['bash',script,'--worker','clock']),
                ('PX4-1',['bash',script,'--worker','px4-race1']),
                ('PX4-2',['bash',script,'--worker','px4-race2']),
                ('Race',['bash',script,'--worker','race'])]
            for name,command in workers:
                log=(self.run_dir/f'{name.lower()}.log').open('w')
                self.logs[name]=log
                self.processes[name]=self.popen(command,env=env,cwd=self.workspace,
                    stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            self.message='Starting Gazebo server, DDS Agent and both PX4 vehicles'
        except Exception as error:
            self.failure=str(error)
            self.stage='failed';self.message=f'Could not start: {error}'
            if self.processes:self.begin_shutdown()

    def vehicle_status(self,index,msg):
        if msg.system_id==index+1:
            self.statuses[index]=(msg.arming_state==msg.ARMING_STATE_ARMED,self.now())

    def signal_worker(self,name,sig):
        process=self.processes.get(name)
        if process is not None:
            try:os.killpg(process.pid,sig)
            except ProcessLookupError:pass

    def begin_shutdown(self):
        if self.stopping:return
        self.stopping=True;self.shutdown_time=self.now()
        self.stage='stopping'
        self.message=(f'Stopping after failure: {self.failure}' if self.failure else
                      'Landing owned vehicles before closing the simulation')
        # Race's existing interrupt path requests Land only while it owns Offboard.
        self.signal_worker('Race',signal.SIGINT)

    def safe_to_stop(self):
        race=self.processes.get('Race')
        if not self.processes:return True
        if race is not None and race.poll() is None:return False
        # A missing observer sample is not proof of disarming: the controller
        # may have received telemetry that this subscriber missed.
        watched=set(self.statuses)
        for index in range(2):
            process=self.processes.get(f'PX4-{index+1}')
            if process is not None:
                if process.poll() is None:watched.add(index)
                else:watched.discard(index)
        return all(index in self.statuses and not self.statuses[index][0]
                   and self.now()-self.statuses[index][1]<2. for index in watched)

    def stop_workers(self):
        for name,process in reversed(list(self.processes.items())):
            self.signal_worker(name,signal.SIGTERM)
            try:process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                # Each worker owns its group; its EXIT trap cleans up the setsid
                # Gazebo/PX4 child groups before this bounded fallback.
                self.signal_worker(name,signal.SIGKILL)
                process.wait(timeout=3)
        for log in self.logs.values():log.close()
        self.shutdown_complete=True;self.stage='stopped'
        self.message=(f'Simulation stopped after failure: {self.failure}' if self.failure
                      else 'Simulation services stopped')

    def tick(self):
        if self.shutdown_complete:return
        if self.stopping:
            if self.safe_to_stop():
                self.stop_workers()
            elif self.now()-self.shutdown_time>180:
                # Local simulated aircraft only: do not leave orphan simulators
                # if DDS itself is unavailable during teardown.
                self.message='Landing confirmation unavailable after 180 s; stopping owned SITL processes'
                self.stop_workers()
            return
        if self.failure:return
        for name,process in self.processes.items():
            code=process.poll()
            if code is None:continue
            if name=='Race':
                if code==0:
                    self.stage='completed';self.message='Race complete — both vehicles landed; close the window to stop services'
                else:
                    self.stage='race stopped';self.message=f'Race controller stopped ({code}); inspect Race/Connections and {self.run_dir}'
                continue
            self.failure=f'{name} stopped ({code}); logs: {self.run_dir}'
            self.stage='failed';self.message=self.failure
            self.begin_shutdown()
            return
        if self.processes.get('Race') is not None and self.processes['Race'].poll() is not None:
            return
        if len(self.statuses)==2:
            self.stage='running';self.message='Live two-vehicle race · simulation services are running in the background'
        elif self.now()-self.start_time>150:
            self.failure='PX4 startup timed out; inspect service logs'
            self.begin_shutdown()

    def state(self):
        return dict(stage=self.stage,message=self.message,failure=self.failure,log_directory=str(self.run_dir),
                    workers={name:('running' if p.poll() is None else f'exited ({p.returncode})')
                             for name,p in self.processes.items()})
