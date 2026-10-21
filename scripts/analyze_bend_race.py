#!/usr/bin/env python3
"""Summarize both flight logs and common-frame relative race telemetry."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from analyze_bend_lap import analyse


def analyse_race(folder):
    summary=json.loads((folder/'summary.json').read_text())
    vehicles=[]
    for path in summary['vehicle_logs']:
        p=Path(path)
        metrics=analyse(p)
        checks=json.loads((p/'waypoints.json').read_text())
        vehicles.append(dict(log=str(p),lap_time_s=metrics['lap_duration_s'],
                             maximum_cross_track_error_m=metrics['max_cross_track_m'],
                             maximum_reference_error_m=metrics['max_reference_error_m'],
                             minimum_interior_speed_mps=metrics['interior_min_measured_speed_mps'],
                             waypoints_passed=checks['passed'],waypoints_total=checks['total'],
                             lap_completed=metrics['lap_completed'],flight_completed=metrics['flight_completed']))
    with (folder/'relative.csv').open() as f: rows=list(csv.DictReader(f))
    racing=[r for r in rows if r['phase_1']==r['phase_2']=='LAP']
    report=dict(summary,vehicles=vehicles)
    if racing:
        report['simultaneous_lap_gap_range_m']=[min(float(r['gap_m']) for r in racing),max(float(r['gap_m']) for r in racing)]
        report['relative_along_track_speed_range_mps']=[min(float(r['relative_along_track_speed_mps']) for r in racing),max(float(r['relative_along_track_speed_mps']) for r in racing)]
        report['simultaneous_lap_duration_s']=float(racing[-1]['sim_time_s'])-float(racing[0]['sim_time_s'])
    time=np.array([float(r['sim_time_s']) for r in rows]);time-=time[0]
    fig,axes=plt.subplots(3,1,figsize=(11,10))
    for key,label in [('gap_m','Measured along-track gap'),('desired_gap_m','Requested gap'),('separation_m','3D separation')]:
        axes[0].plot(time,[float(r[key]) for r in rows],label=label)
    axes[0].set(ylabel='Distance (m)');axes[0].legend()
    for key,label in [('along_track_speed_1_mps','Leader'),('along_track_speed_2_mps','Follower')]:
        axes[1].plot(time,[float(r[key]) for r in rows],label=label)
    axes[1].set(ylabel='Along-track speed (m/s)');axes[1].legend()
    for n in (1,2): axes[2].plot([float(r[f'x{n}_m']) for r in rows],[float(r[f'y{n}_m']) for r in rows],label=f'Vehicle {n}',linewidth=1)
    axes[2].set(xlabel='World X (m)',ylabel='World Y (m)');axes[2].axis('equal');axes[2].legend()
    for ax in axes: ax.grid(alpha=.25)
    fig.suptitle('Two-vehicle Bend race — PX4 estimates')
    fig.tight_layout();fig.savefig(folder/'race_diagnostics.png',dpi=150);plt.close(fig)
    (folder/'race_metrics.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('race',type=Path)
    print(json.dumps(analyse_race(p.parse_args().race),indent=2))
