#!/usr/bin/env python3
"""Export a presentation pack: prediction, flight, IMM and envelope evidence.

No ROS/Gazebo or route/controller settings are required. Map colours belong to
the observed position at forecast issue, not the predicted endpoint.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from dataclasses import asdict
import time
import subprocess
import html
import platform

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize, LinearSegmentedColormap
import numpy as np

from replay_risk_baseline import load, run as run_risk_analysis
from directional_envelope import selected_envelope
from risk_baseline import (MODELS, CT_SPEED_FLOOR_MPS, coordinated_turn_rate,
                           observed_at, predict, state_from_history)
from imm_predictor import IMMSettings, RecordedIMM

ANALYSIS_MODELS=MODELS+('IMM',)
ROOT=Path(__file__).resolve().parents[1]
MODEL_COLORS={'CV':'#3276ac','CA':'#b56812','CT':'#883ca0','IMM':'#167c5a'}


def find_race(folder=None):
    """Resolve a completed race without importing ROS-dependent viewers."""
    if folder is None:
        base=Path.home()/'.ros/airspeeder/px4_laps'
        candidates=sorted(base.glob('race_*/summary.json'),reverse=True)
        path=next((p for p in candidates if json.loads(p.read_text()).get('completed')),None)
        if path is None:
            raise ValueError('No completed race found; supply --race.')
        folder=path.parent
    summary=json.loads((folder/'summary.json').read_text())
    if not summary.get('completed'):
        raise ValueError('Use a completed race recording.')
    paths=[Path(p)/'positions.csv' for p in summary['vehicle_logs']]
    if len(paths)!=2:
        raise ValueError('Expected two vehicle position logs.')
    return folder,paths


def evaluate(times,positions,horizons,interval=.5,history=.5,max_gap=.15,
             imm_settings=None,diagnostics=None):
    """All models/horizons share accepted issue times within this vehicle lap.

    Future observations are read only for scoring, never for the state fit.
    Reject the entire issue window if any requested truth bracket is missing.
    """
    rows=[];skipped=0
    tracker=RecordedIMM(times,positions,history,max_gap,imm_settings)
    diagnostics=diagnostics if diagnostics is not None else {}
    diagnostics.update(probabilities=[],filtered_rows=[],processing_seconds=0.)
    start=times[0]+history;stop=times[-1]-max(horizons)
    for stamp in np.arange(start,stop,interval):
        before=time.perf_counter()
        imm=tracker.advance(float(stamp))
        diagnostics['processing_seconds']+=time.perf_counter()-before
        state=state_from_history(times,positions,stamp,history,max_gap)
        truth=observed_at(times,positions,stamp+np.asarray(horizons),max_gap)
        origin=observed_at(times,positions,[stamp],max_gap)
        if state is None or truth is None or origin is None or imm is None:
            skipped+=1
            continue
        before=time.perf_counter()
        imm_forecasts,imm_covariances,filtered=imm.forecast(
            np.asarray(horizons)+stamp-imm.stamp)
        diagnostics['processing_seconds']+=time.perf_counter()-before
        diagnostics['probabilities'].append(dict(issue_time_s=float(stamp),
            lap_elapsed_s=float(stamp-times[0]),
            observed_sample_time_s=imm.stamp,
            ct_filter_turn_rate_rad_s=float(imm.means[2,9]),
            **{f'probability_{model}':float(weight) for model,weight in zip(MODELS,imm.weights)}))
        for model in ANALYSIS_MODELS:
            forecasts=imm_forecasts if model=='IMM' else predict(state,horizons,model)
            for horizon,forecast,actual in zip(horizons,forecasts,truth):
                row=dict(model=model,issue_time_s=float(stamp),
                         lap_elapsed_s=float(stamp-times[0]),horizon_s=float(horizon),
                         target_time_s=float(stamp+horizon),
                         error_m=float(np.linalg.norm(forecast-actual)),
                         causal_fit_turn_rate_rad_s=coordinated_turn_rate(state))
                heading=float(np.arctan2(state[1][1],state[1][0]))
                error=forecast-actual;c=np.cos(heading);s=np.sin(heading)
                heading_defined=bool(np.linalg.norm(state[1][:2])>=CT_SPEED_FLOOR_MPS)
                row.update(issue_heading_rad=heading,
                    issue_heading_defined=heading_defined,
                    issue_horizontal_speed_mps=float(np.linalg.norm(state[1][:2])),
                    error_along_m=float(c*error[0]+s*error[1]) if heading_defined else None,
                    error_left_m=float(-s*error[0]+c*error[1]) if heading_defined else None,
                    error_vertical_m=float(error[2]))
                for prefix,point in (('issue',origin[0]),('predicted',forecast),('observed',actual)):
                    row.update({f'{prefix}_{axis}_m':float(value) for axis,value in zip('xyz',point)})
                rows.append(row)
        for model in MODELS:
            for horizon,forecast,actual in zip(horizons,filtered[model],truth):
                diagnostics['filtered_rows'].append(dict(model=f'Filtered {model}',
                    issue_time_s=float(stamp),lap_elapsed_s=float(stamp-times[0]),
                    horizon_s=float(horizon),error_m=float(np.linalg.norm(forecast-actual))))
        # Full forecast position covariance retains between-mode disagreement.
        for horizon,covariance in zip(horizons,imm_covariances):
            row=next(r for r in reversed(rows) if r['model']=='IMM' and r['horizon_s']==horizon)
            for a in range(3):
                for b in range(3):row[f'covariance_{"xyz"[a]}{"xyz"[b]}_m2']=float(covariance[a,b])
    diagnostics['resets']=tracker.resets
    return rows,skipped


def statistics(rows):
    result=[]
    keys=sorted({(r['vehicle'],r['model'],r['horizon_s']) for r in rows})
    for vehicle,model,horizon in keys:
        values=np.array([r['error_m'] for r in rows
                         if (r['vehicle'],r['model'],r['horizon_s'])==(vehicle,model,horizon)])
        result.append(dict(vehicle=vehicle,model=model,horizon_s=horizon,count=len(values),
                           rmse_m=float(np.sqrt(np.mean(values**2))),
                           mean_error_m=float(values.mean()),p95_m=float(np.percentile(values,95)),
                           maximum_m=float(values.max())))
    return result


def save_figure(fig,output,stem,formats,dpi):
    for extension in formats:
        fig.savefig(output/f'{stem}.{extension}',dpi=dpi,bbox_inches='tight')
    plt.close(fig)


def break_gaps(times,values,max_gap):
    """Insert NaNs so plotted lines cannot bridge unavailable observations."""
    times=np.asarray(times,dtype=float);values=np.asarray(values,dtype=float)
    breaks=np.flatnonzero(np.diff(times)>max_gap)+1
    return np.insert(times,breaks,np.nan),np.insert(values,breaks,np.nan,axis=0)


def render(rows,streams,horizons,output,formats,dpi,color_max,max_gap=.15):
    cmap=LinearSegmentedColormap.from_list('error_green_red',
                                          ['#16885b','#d9d65c','#f4a340','#c52e36'])
    norm=Normalize(0,color_max,clip=True)
    for horizon in horizons:
        fig,axes=plt.subplots(len(streams),len(ANALYSIS_MODELS),figsize=(17,4.7*len(streams)),
                              squeeze=False,layout='constrained')
        for vehicle,(times,positions) in enumerate(streams,1):
            for column,model in enumerate(ANALYSIS_MODELS):
                ax=axes[vehicle-1,column]
                selected=[r for r in rows if r['vehicle']==vehicle
                          and r['model']==model and r['horizon_s']==horizon]
                _,trace=break_gaps(times,positions,max_gap)
                ax.plot(trace[:,0],trace[:,1],color='.83',lw=2,zorder=1)
                if selected:
                    ax.scatter([r['issue_x_m'] for r in selected],[r['issue_y_m'] for r in selected],
                               c=[r['error_m'] for r in selected],cmap=cmap,norm=norm,
                               s=12,linewidths=0,zorder=2)
                ax.plot(*positions[0,:2],marker='o',ms=5,mfc='white',mec='.2',zorder=3)
                ax.set(title=f'Vehicle {vehicle} · {model}',xlabel='World X (m)',ylabel='World Y (m)')
                ax.set_aspect('equal',adjustable='box');ax.grid(alpha=.15)
        fig.suptitle(f'Prediction error along the recorded lap · {horizon:g} s horizon\n'
                     'Colour at forecast issue location · 3D position error against later PX4 estimates',
                     fontsize=13)
        bar=fig.colorbar(plt.cm.ScalarMappable(norm=norm,cmap=cmap),ax=axes.ravel().tolist(),
                         shrink=.8,extend='max')
        bar.set_label(f'Position error (m) · display saturates at {color_max:.2f} m')
        save_figure(fig,output,f'lap_error_map_{horizon:g}s',formats,dpi)

    fig,axes=plt.subplots(len(streams),len(horizons),figsize=(4*len(horizons),6),
                          squeeze=False,layout='constrained',sharey=True)
    colors={'CV':'#3276ac','CA':'#b56812','CT':'#883ca0','IMM':'#167c5a'}
    for vehicle in range(1,len(streams)+1):
        for column,horizon in enumerate(horizons):
            ax=axes[vehicle-1,column]
            for model in ANALYSIS_MODELS:
                selected=[r for r in rows if r['vehicle']==vehicle
                          and r['model']==model and r['horizon_s']==horizon]
                # Points avoid drawing fictitious continuous curves across missing windows.
                ax.scatter([r['lap_elapsed_s'] for r in selected],[r['error_m'] for r in selected],
                           s=5,color=colors[model],alpha=.65,label=model)
            ax.set(title=f'Vehicle {vehicle} · {horizon:g} s',xlabel='Time since lap log start (s)',
                   ylabel='3D position error (m)')
            ax.grid(alpha=.2)
    axes[0,0].legend(markerscale=2)
    fig.suptitle('Prediction error over one recorded lap · common issue times across models\n'
                 'Full error range; no colour-scale clipping applied',fontsize=13)
    save_figure(fig,output,'prediction_error_over_time',formats,dpi)


def render_probabilities(rows,output,formats,dpi):
    fig,axes=plt.subplots(2,1,figsize=(13,6),layout='constrained')
    for vehicle,ax in enumerate(axes,1):
        selected=[r for r in rows if r['vehicle']==vehicle]
        for model in MODELS:
            ax.scatter([r['lap_elapsed_s'] for r in selected],
                       [r[f'probability_{model}'] for r in selected],s=5,label=model)
        ax.set(title=f'Vehicle {vehicle}',xlabel='Time since lap log start (s)',
               ylabel='Model probability',ylim=(-.02,1.02))
        ax.grid(alpha=.2);ax.legend(loc='upper right')
    fig.suptitle('Standard IMM · posterior motion-model probabilities\n'
                 'Causal measurement likelihoods and Markov transitions; not collision probabilities')
    save_figure(fig,output,'imm_model_probabilities',formats,dpi)


def write_csv(path,rows):
    fields=list(dict.fromkeys(key for row in rows for key in row))
    with path.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(rows)


def figure_axes(rows=1,columns=1,height=6.75):
    fig,axes=plt.subplots(rows,columns,figsize=(12,height),squeeze=False,layout='constrained')
    for ax in axes.flat:ax.grid(alpha=.2)
    return fig,axes


def subset(rows,vehicle,model,horizon):
    return [r for r in rows if r['vehicle']==vehicle and r['model']==model and r['horizon_s']==horizon]


def grouped_statistics(rows,threshold_deg_s):
    grouped=[]
    for group in ('Low turn rate','High turn rate'):
        selected=[r for r in rows if r['issue_horizontal_speed_mps']>=CT_SPEED_FLOOR_MPS
                  and (abs(np.degrees(r['causal_fit_turn_rate_rad_s']))>=threshold_deg_s)==
                  (group=='High turn rate')]
        grouped.extend(dict(turn_group=group,**row) for row in statistics(selected))
    return grouped


def render_prediction_comparisons(rows,filtered,streams,horizons,output,formats,dpi,threshold,max_gap=.15):
    horizon=max(horizons);stats=statistics(rows);groups=grouped_statistics(rows,threshold)
    write_csv(output/'prediction_metrics.csv',stats)
    write_csv(output/'turn_group_metrics.csv',groups)
    fig,axes=figure_axes(2,2,8.)
    for vehicle in (1,2):
        for column,(key,label) in enumerate((('rmse_m','RMSE'),('p95_m','95th percentile'))):
            ax=axes[vehicle-1,column]
            for model in ANALYSIS_MODELS:
                selected=[r for r in stats if r['vehicle']==vehicle and r['model']==model]
                ax.plot([r['horizon_s'] for r in selected],[r[key] for r in selected],
                        '-o',color=MODEL_COLORS[model],label=model)
            ax.set(title=f'Vehicle {vehicle} · {label}',xlabel='Prediction horizon (s)',ylabel='3D position error (m)')
    axes[0,0].legend(ncol=4);fig.suptitle('How prediction error grows with horizon')
    save_figure(fig,output,'accuracy_vs_horizon',formats,dpi)

    fig,axes=figure_axes(1,2)
    for vehicle in (1,2):
        ax=axes[0,vehicle-1]
        for model in ANALYSIS_MODELS:
            values=np.sort([r['error_m'] for r in subset(rows,vehicle,model,horizon)])
            ax.step(values,np.arange(1,len(values)+1)/len(values),where='post',
                    label=model,color=MODEL_COLORS[model])
        ax.axhline(.95,color='.5',ls=':',lw=1)
        ax.set(title=f'Vehicle {vehicle}',xlabel='3D position error (m)',ylabel='Fraction of forecasts at or below error',
               ylim=(0,1.02));ax.legend()
    fig.suptitle(f'Error distribution · {horizon:g} s horizon\nEmpirical CDF; overlapping forecasts are correlated')
    save_figure(fig,output,'prediction_error_distribution',formats,dpi)

    fig,axes=figure_axes(1,2)
    for vehicle in (1,2):
        ax=axes[0,vehicle-1]
        for model in ANALYSIS_MODELS:
            selected=subset(rows,vehicle,model,horizon)
            ax.scatter([r['issue_horizontal_speed_mps'] for r in selected],
                       [r['error_m'] for r in selected],s=7,alpha=.4,label=model,color=MODEL_COLORS[model])
        ax.set(title=f'Vehicle {vehicle}',xlabel='Causal estimated horizontal speed (m/s)',
               ylabel='3D position error (m)');ax.legend()
    fig.suptitle(f'Prediction error versus speed · {horizon:g} s horizon\n'
                 'Descriptive association; speed, turning and acceleration are not controlled independently')
    save_figure(fig,output,'error_vs_speed',formats,dpi)

    fig,axes=figure_axes(1,2)
    for vehicle in (1,2):
        ax=axes[0,vehicle-1];locations=np.arange(2)
        for j,model in enumerate(ANALYSIS_MODELS):
            values=[];counts=[]
            for group in ('Low turn rate','High turn rate'):
                row=next((r for r in groups if r['vehicle']==vehicle and r['model']==model
                          and r['horizon_s']==horizon and r['turn_group']==group),None)
                values.append(row['rmse_m'] if row else np.nan);counts.append(row['count'] if row else 0)
            bars=ax.bar(locations+(j-1.5)*.19,values,width=.19,label=model,color=MODEL_COLORS[model])
            for bar,count in zip(bars,counts):
                if np.isfinite(bar.get_height()):
                    ax.annotate(f'n={count}',(bar.get_x()+bar.get_width()/2,bar.get_height()),
                                ha='center',va='bottom',fontsize=8,rotation=90,xytext=(0,4),textcoords='offset points')
        ax.set_xticks(locations,['Low turn rate','High turn rate'])
        ax.set(title=f'Vehicle {vehicle}',ylabel='3D position RMSE (m)')
        ax.margins(y=.35);ax.legend(ncol=2)
    fig.suptitle(f'Motion-group comparison · {horizon:g} s horizon\n'
                 f'Issue-time |estimated turn rate| split at {threshold:g}°/s; moving samples only')
    top=max((r['rmse_m'] for r in groups if r['horizon_s']==horizon),default=1.)
    for ax in axes.flat:ax.set_ylim(0,max(top*1.4,1e-9))
    save_figure(fig,output,'accuracy_by_turn_rate',formats,dpi)

    fig,axes=figure_axes(2,3,8.)
    for vehicle in (1,2):
        for column,(key,label) in enumerate((('error_along_m','Along movement'),('error_left_m','Left of movement'),
                                             ('error_vertical_m','Vertical'))):
            ax=axes[vehicle-1,column]
            boxes=ax.boxplot([[r[key] for r in subset(rows,vehicle,m,horizon) if r[key] is not None] for m in ANALYSIS_MODELS],
                             labels=ANALYSIS_MODELS,patch_artist=True,showfliers=False)
            for patch,model in zip(boxes['boxes'],ANALYSIS_MODELS):patch.set_facecolor(MODEL_COLORS[model]);patch.set_alpha(.55)
            ax.axhline(0,color='.4',lw=1)
            ax.set(title=f'Vehicle {vehicle} · {label}',ylabel='Signed prediction minus observation (m)')
    for column in range(3):
        limits=[ax.get_ylim() for ax in axes[:,column]]
        for ax in axes[:,column]:ax.set_ylim(min(v[0] for v in limits),max(v[1] for v in limits))
    fig.suptitle(f'Where predictions miss · {horizon:g} s horizon\n'
                 'Median/IQR, whiskers 1.5×IQR; outliers hidden here only\n'
                 'Horizontal components exclude undefined motion direction')
    save_figure(fig,output,'signed_error_components',formats,dpi)

    fig,axes=figure_axes(1,2)
    filtered_stats=statistics(filtered)
    labels=['CV','CA','CT','Filtered\nCV','Filtered\nCA','Filtered\nCT','IMM']
    for vehicle in (1,2):
        source=stats+filtered_stats
        values=[next(r['rmse_m'] for r in source if r['vehicle']==vehicle and r['model']==model
                     and r['horizon_s']==horizon) for model in ['CV','CA','CT','Filtered CV','Filtered CA','Filtered CT','IMM']]
        axes[0,vehicle-1].bar(np.arange(7),values,
            color=[MODEL_COLORS[m] for m in ['CV','CA','CT','CV','CA','CT','IMM']],
            alpha=.8)
        axes[0,vehicle-1].set_xticks(np.arange(7),labels,fontsize=9)
        axes[0,vehicle-1].set(title=f'Vehicle {vehicle}',ylabel='3D position RMSE (m)')
    fig.suptitle(f'Filtering versus model interaction · {horizon:g} s horizon\n'
                 'Filtered controls share IMM initialisation/noise, without interaction; original baselines retain quadratic fit')
    save_figure(fig,output,'filtering_vs_imm',formats,dpi)

    # Choose examples using motion alone, never the resulting prediction error.
    examples=[]
    fig,axes=figure_axes(2,2,9.)
    for vehicle,(times,positions) in enumerate(streams,1):
        candidates=[r for r in subset(rows,vehicle,'CV',horizon)
                    if r['issue_horizontal_speed_mps']>=CT_SPEED_FLOOR_MPS]
        if not candidates:candidates=subset(rows,vehicle,'CV',horizon)
        low=min(candidates,key=lambda r:(abs(r['causal_fit_turn_rate_rad_s']),-r['issue_horizontal_speed_mps']))
        high=max(candidates,key=lambda r:abs(r['causal_fit_turn_rate_rad_s']))
        for column,(label,chosen) in enumerate((('Lowest turn rate',low),('Highest turn rate',high))):
            ax=axes[vehicle-1,column];stamp=chosen['issue_time_s']
            origin=np.array([chosen['issue_x_m'],chosen['issue_y_m']])
            mask=(times>=stamp)&(times<=stamp+horizon)
            _,observed=break_gaps(times[mask],positions[mask,:2]-origin,max_gap)
            ax.plot(observed[:,0],observed[:,1],color='.15',lw=2.5,label='Recorded path')
            for model in ANALYSIS_MODELS:
                selected=sorted([r for r in rows if r['vehicle']==vehicle and r['model']==model
                                 and r['issue_time_s']==stamp],key=lambda r:r['horizon_s'])
                # Forecast samples, joined for illustration, not dense model trajectories.
                points=np.array([[r['predicted_x_m'],r['predicted_y_m']] for r in selected])-origin
                ax.plot(points[:,0],points[:,1],'-o',ms=4,color=MODEL_COLORS[model],label=model)
            ax.scatter([0],[0],marker='*',s=80,color='black',label='Issue location')
            ax.set(title=f'Vehicle {vehicle} · {label}\nLap +{chosen["lap_elapsed_s"]:.1f} s',
                   xlabel='World X offset (m)',ylabel='World Y offset (m)')
            ax.set_aspect('equal',adjustable='datalim')
            examples.append(dict(vehicle=vehicle,selection=label,issue_time_s=stamp,
                                 lap_elapsed_s=chosen['lap_elapsed_s'],turn_rate_deg_s=
                                 float(np.degrees(chosen['causal_fit_turn_rate_rad_s']))))
    axes[0,0].legend(fontsize=8)
    fig.suptitle('Example forecasts against the recorded path\nExamples selected by motion, not error; coloured markers are horizon endpoints')
    save_figure(fig,output,'example_forecasts',formats,dpi)
    return groups,examples


def render_flight_evidence(paths,streams,rows,output,formats,dpi,horizon,max_gap=.15):
    fig,axes=figure_axes(1,2)
    for vehicle,(times,positions) in enumerate(streams,1):
        _,trace=break_gaps(times,positions,max_gap)
        axes[0,0].plot(trace[:,0],trace[:,1],label=f'Vehicle {vehicle}',lw=1.3)
        selected=subset(rows,vehicle,'CV',horizon)
        axes[0,1].scatter([r['lap_elapsed_s'] for r in selected],
                         [r['issue_horizontal_speed_mps'] for r in selected],s=5,label=f'Vehicle {vehicle}')
    axes[0,0].set(xlabel='World X (m)',ylabel='World Y (m)',title='Recorded lap paths')
    axes[0,0].set_aspect('equal',adjustable='datalim');axes[0,0].legend()
    axes[0,1].set(xlabel='Time since each lap log start (s)',ylabel='Horizontal speed (m/s)',
                  title='Speed from causal position-history fit');axes[0,1].legend()
    fig.suptitle('Established two-vehicle race dataset · PX4 estimates')
    save_figure(fig,output,'recorded_race_overview',formats,dpi)
    flight_metrics=[];waypoint_metrics=[];missing=[];inputs=[]
    fig,axes=figure_axes(2,2,8.);has_flight=False
    waypoint_fig,waypoint_axes=figure_axes(1,2);has_checks=False
    for vehicle,path in enumerate(paths,1):
        flight_path=path.with_name('flight.csv')
        if flight_path.exists():
            inputs.append(flight_path)
            with flight_path.open() as stream:
                samples=[r for r in csv.DictReader(stream) if r['phase']=='LAP']
            if len(samples)>=2:
                has_flight=True
                fields=('sim_time_s','phase_distance_m','measured_horizontal_speed_mps','reference_speed_mps',
                        'reference_error_m','cross_track_m')
                data={key:np.array([float(r[key]) for r in samples]) for key in fields}
                if not all(np.isfinite(values).all() for values in data.values()):
                    raise ValueError(f'Nonfinite LAP flight metrics in {flight_path}')
                t=data['sim_time_s']-data['sim_time_s'][0]
                for key,label in (('measured_horizontal_speed_mps','Measured'),('reference_speed_mps','Reference')):
                    axes[0,vehicle-1].plot(*break_gaps(t,data[key],max_gap),lw=1,label=label)
                for key,label in (('reference_error_m','Reference'),('cross_track_m','Cross-track')):
                    axes[1,vehicle-1].plot(*break_gaps(t,data[key],max_gap),lw=1,label=label)
                distance=data['phase_distance_m'];interior=(distance>120)&(distance<distance.max()-120)
                flight_metrics.append(dict(vehicle=vehicle,lap_duration_s=float(t[-1]),
                    maximum_reference_error_m=float(data['reference_error_m'].max()),
                    maximum_cross_track_error_m=float(data['cross_track_m'].max()),
                    minimum_interior_horizontal_speed_mps=float(data['measured_horizontal_speed_mps'][interior].min())
                        if interior.any() else None,interior_exclusion_m=120.))
            else:missing.append(f'Vehicle {vehicle}: insufficient LAP flight.csv rows')
        else:missing.append(f'Vehicle {vehicle}: flight.csv unavailable; no controller metrics inferred')
        check_path=path.with_name('waypoints.json')
        if check_path.exists():
            inputs.append(check_path);checks=json.loads(check_path.read_text())
            points=[p for p in checks.get('waypoints',[]) if p.get('measured_closest_distance_m') is not None]
            if points:
                has_checks=True;ax=waypoint_axes[0,vehicle-1]
                ax.scatter([p['index'] for p in points],[p['measured_closest_distance_m'] for p in points],
                           s=15,label='Measured closest passage')
                ax.plot([p['index'] for p in points],[p['radius_m'] for p in points],color='.4',ls='--',
                        label='Configured acceptance radius')
                ax.set(title=f'Vehicle {vehicle}',xlabel='Waypoint index',ylabel='3D distance (m)');ax.legend()
            waypoint_metrics.append(dict(vehicle=vehicle,passed=checks.get('passed'),total=checks.get('total'),
                                         all_passed=checks.get('all_passed'),source=str(check_path)))
        else:missing.append(f'Vehicle {vehicle}: waypoints.json unavailable; no waypoint claims inferred')
    for vehicle in (1,2):
        axes[0,vehicle-1].set(title=f'Vehicle {vehicle}',xlabel='Time since LAP phase start (s)',ylabel='Speed (m/s)')
        axes[1,vehicle-1].set(xlabel='Time since LAP phase start (s)',ylabel='Tracking error (m)')
        for ax in axes[:,vehicle-1]:
            if ax.lines:ax.legend()
            else:ax.text(.5,.5,'Instrumented flight data unavailable',transform=ax.transAxes,ha='center')
    if has_flight:
        fig.suptitle('Flight behaviour baseline · LAP phase only\nController references are context, never predictor inputs')
        save_figure(fig,output,'flight_speed_and_tracking',formats,dpi)
    else:plt.close(fig)
    if has_checks:
        waypoint_fig.suptitle('Measured waypoint passage evidence\nClosest-distance estimates from recorded segments; ordered status retained in source log')
        save_figure(waypoint_fig,output,'waypoint_passage',formats,dpi)
    else:plt.close(waypoint_fig)
    write_csv(output/'flight_metrics.csv',flight_metrics)
    return dict(vehicles=flight_metrics,waypoint_checks=waypoint_metrics,unavailable=missing),inputs


def analyse_risk_pack(paths,args,settings):
    dummy=(np.zeros(3),np.zeros(3),np.zeros(3))
    selected_envelope([dummy,dummy],[0.,2.],'CV',settings)
    axes=settings['pair_axes_m']
    risk_args=argparse.Namespace(positions=paths,output=args.output/'risk_analysis',
        history_s=args.history_s,interval_s=args.interval_s,max_gap_s=args.max_gap_s,
        pair_clearance_m=settings['pair_clearance_m'],response_s=settings['response_s'],
        pair_lateral_clearance_m=axes[1],pair_vertical_clearance_m=axes[2],
        uncertainty_growth_mps=settings['uncertainty_growth_mps'],
        heading_speed_floor_mps=settings['heading_speed_floor_mps'],
        forward_time_s=settings.get('forward_time_s',.5),rear_time_s=settings.get('rear_time_s',.1),
        lateral_time_s=settings.get('lateral_time_s',1.),lateral_uncertainty_m=settings.get('lateral_uncertainty_m',[0.,0.]),
        lateral_release_s=settings.get('lateral_release_s',1.),
        lateral_smoothing_max_gap_s=settings.get('lateral_smoothing_max_gap_s',.75))
    # The existing report uses longitudinal pair clearance as its base X axis.
    if axes[0]!=settings['pair_clearance_m']:
        raise ValueError('Risk pack currently requires pair_axes_m[0] == pair_clearance_m.')
    if min(t[-1] for t,p in map(load,paths))-max(t[0] for t,p in map(load,paths))<=args.history_s+2:
        return None,[],'Insufficient common telemetry for the 2 s risk horizon'
    report=run_risk_analysis(risk_args)
    samples=[json.loads(line) for line in (risk_args.output/'risk_samples.jsonl').read_text().splitlines()]
    return report,samples,None


def render_risk_evidence(samples,output,formats,dpi,interval=.5):
    first=min(r['time_s'] for r in samples);flat=[]
    for row in samples:
        shape=row['directional']
        flat.append(dict(time_s=row['time_s'],elapsed_s=row['time_s']-first,model=row['model'],
            separation_m=row['cv_cpa']['distance'],cv_window_dcpa_m=row['cv_cpa']['window_dcpa'],
            cv_window_tcpa_s=row['cv_cpa']['window_tcpa'],
            symmetric_clearance=row['heading_aware']['minimum_normalized_clearance'],
            directional_clearance=shape['minimum_normalized_clearance'],
            raw_directional_entry_s=shape['raw_first_entry_s'],retained_directional_entry_s=shape['first_entry_s']))
    write_csv(output/'risk_timeline.csv',flat)
    cv=[r for r in flat if r['model']=='CV'];t=[r['elapsed_s'] for r in cv]
    fig,axes=figure_axes(2,1)
    axes[0,0].plot(*break_gaps(t,[r['separation_m'] for r in cv],interval*1.5),label='Estimated centre separation · causal fit')
    axes[0,0].plot(*break_gaps(t,[r['cv_window_dcpa_m'] for r in cv],interval*1.5),label='Predicted CV closest separation · 2 s window')
    axes[0,0].set(ylabel='Distance (m)');axes[0,0].legend()
    axes[1,0].plot(*break_gaps(t,[r['cv_window_tcpa_s'] for r in cv],interval*1.5),color='#3276ac')
    axes[1,0].set(xlabel='Time since first common analysis window (s)',ylabel='CV window TCPA (s)',ylim=(-.05,2.05))
    fig.suptitle('Pair separation and CV closest approach\nRecomputed from time-aligned causal fits; distinct from original 3 s race-log baseline')
    save_figure(fig,output,'separation_and_cpa',formats,dpi)

    fig,axes=figure_axes(3,1,9.)
    for j,model in enumerate(MODELS):
        selected=[r for r in flat if r['model']==model];ax=axes[j,0]
        for key,label in (('symmetric_clearance','Symmetric baseline'),('directional_clearance','Directional + retention')):
            ax.plot(*break_gaps([r['elapsed_s'] for r in selected],[r[key] for r in selected],interval*1.5),
                    label=label,lw=1)
        ax.axhline(0,color='black',ls='--',lw=1);ax.set(title=model,ylabel='Minimum normalised clearance')
        ax.legend(loc='upper right')
    axes[-1,0].set_xlabel('Time since first common analysis window (s)')
    fig.suptitle('Predicted boundary proximity · 2 s forecast\nZero = experimental boundary; negative = predicted penetration, not a collision label')
    save_figure(fig,output,'envelope_risk_comparison',formats,dpi)

    fig,axes=figure_axes(1,1)
    for j,model in enumerate(MODELS):
        selected=[r for r in flat if r['model']==model]
        for offset,key,label,color in ((-.15,'raw_directional_entry_s','Raw','#b56812'),
                                       (.15,'retained_directional_entry_s','Retained','#167c5a')):
            hits=[r for r in selected if r[key] is not None]
            axes[0,0].scatter([r['elapsed_s'] for r in hits],[j+offset]*len(hits),marker='|',s=130,
                             color=color,label=label if j==0 else None)
    axes[0,0].set_yticks(range(3),MODELS)
    axes[0,0].set(xlabel='Time since first common analysis window (s)',ylabel='Predictor',ylim=(-.6,2.6))
    axes[0,0].legend();fig.suptitle('When directional boundaries predict an entry\n'
        'Each tick is a forecast window with entry within 2 s; adjacent ticks are correlated, not independent events')
    save_figure(fig,output,'boundary_entry_windows',formats,dpi)

    extent_rows=[]
    for row in samples:
        for vehicle in row['directional']['per_vehicle']:
            e=vehicle['issue_extents_m'];raw=vehicle['raw_issue_extents_m']
            extent_rows.append(dict(model=row['model'],vehicle=vehicle['ownship'],
                time_s=row['time_s'],elapsed_s=row['time_s']-first,front_m=e[0],rear_m=e[1],
                left_m=e[2],right_m=e[3],raw_left_m=raw[2],raw_right_m=raw[3]))
    write_csv(output/'envelope_extents.csv',extent_rows)
    for stem,pairs,title in (
        ('envelope_front_rear',(('front_m','Front'),('rear_m','Rear')),'Speed-dependent front/rear extent'),
        ('envelope_left_right',(('left_m','Left retained'),('right_m','Right retained'),
                               ('raw_left_m','Left raw'),('raw_right_m','Right raw')),
         'Turn-side shaping and lateral retention')):
        fig,axes=figure_axes(2,3,8.)
        for vehicle in (1,2):
            for j,model in enumerate(MODELS):
                selected=[r for r in extent_rows if r['vehicle']==vehicle and r['model']==model]
                ax=axes[vehicle-1,j]
                for key,label in pairs:
                    ax.plot(*break_gaps([r['elapsed_s'] for r in selected],[r[key] for r in selected],interval*1.5),
                            label=label,ls=':' if key.startswith('raw') else '-',lw=1)
                ax.set(title=f'Vehicle {vehicle} · {model}',xlabel='Common elapsed time (s)',ylabel='Extent from vehicle (m)')
                ax.legend(fontsize=8)
        fig.suptitle(title+'\nExperimental combined pair-displacement margins; not physical vehicle dimensions')
        save_figure(fig,output,stem,formats,dpi)
    return extent_rows


def render_envelope_snapshots(samples,output,formats,dpi):
    candidates=[r for r in samples if r['model']=='CT'];fig,axes=figure_axes(2,2,9.)
    selected_examples=[];bounds=[]
    theta=np.linspace(0,2*np.pi,241)
    for vehicle in (1,2):
        def extents(row):return row['directional']['per_vehicle'][vehicle-1]['issue_extents_m']
        moving=[r for r in candidates if not r['directional']['per_vehicle'][vehicle-1]['isotropic_fallback']]
        moving=moving or candidates
        front_threshold=np.percentile([extents(r)[0] for r in moving],75)
        fast=[r for r in moving if extents(r)[0]>=front_threshold]
        low=min(fast,key=lambda r:(abs(extents(r)[2]-extents(r)[3]),-extents(r)[0]))
        high=max(candidates,key=lambda r:abs(extents(r)[2]-extents(r)[3]))
        for column,(label,row) in enumerate((('Fast low-asymmetry sample',low),('Greatest lateral asymmetry',high))):
            ax=axes[vehicle-1,column];e=extents(row)
            local_x=np.cos(theta)*np.where(np.cos(theta)>=0,e[0],e[1])
            local_y=np.sin(theta)*np.where(np.sin(theta)>=0,e[2],e[3])
            for fraction in (.25,.5,1.):
                ax.fill(-fraction*local_y,fraction*local_x,color='#167c5a',alpha=.09)
                ax.plot(-fraction*local_y,fraction*local_x,color='#167c5a',lw=.8)
            sym=row['heading_aware']['per_vehicle'][vehicle-1]['issue_semi_axes_m']
            bounds.append((max(e[2],e[3],sym[1]),max(e[0],sym[0]),max(e[1],sym[0])))
            ax.plot(-sym[1]*np.sin(theta),sym[0]*np.cos(theta),'--',color='#3276ac',label='Symmetric baseline')
            ax.plot(-local_y,local_x,color='#167c5a',lw=2,label='Directional + retention')
            ax.scatter([0],[0],marker='^',s=55,color='.15',label='Vehicle location')
            ax.set(title=f'Vehicle {vehicle} · {label}\nRecorded time {row["time_s"]:.2f} s',
                   xlabel='Right of movement (m)',ylabel='Ahead of movement (m)')
            ax.set_aspect('equal',adjustable='box')
            selected_examples.append(dict(vehicle=vehicle,selection=label,time_s=row['time_s'],extents_m=e))
    axes[0,0].legend(fontsize=8)
    for ax in axes.flat:
        ax.set_xlim(-1.15*max(b[0] for b in bounds),1.15*max(b[0] for b in bounds))
        ax.set_ylim(-1.15*max(b[2] for b in bounds),1.15*max(b[1] for b in bounds))
    fig.suptitle('Safety-envelope shape examples · CT motion model\n'
                 'Metre scale; 25/50/100% radial layers; illustrative pair boundaries, not aircraft volumes')
    save_figure(fig,output,'envelope_shape_examples',formats,dpi)
    return selected_examples


def write_presentation_guide(output,summary,examples,risk_samples):
    guide=[
        '# Airspeeder presentation evidence',
        '',
        'Start with these five figures: recorded_race_overview, lap_error_map_2s (or your chosen horizon), '
        'accuracy_vs_horizon, imm_model_probabilities and envelope_shape_examples.',
        '',
        '| Figure | Discussion it supports |',
        '|---|---|',
        '| recorded_race_overview | Established two-vehicle motion dataset and lap context |',
        '| flight_speed_and_tracking / waypoint_passage | Flight baseline, tracking and measured guide passage |',
        '| lap_error_map_* | Where each predictor struggles along the lap |',
        '| accuracy_vs_horizon | How errors grow as prediction horizon increases |',
        '| prediction_error_distribution | Typical versus tail error, without hiding large samples |',
        '| error_vs_speed | Error association with speed; not an isolated causal effect |',
        '| accuracy_by_turn_rate | Low/high turn-rate comparison; a motion proxy, not hand-labelled corners |',
        '| signed_error_components | Along, lateral and vertical prediction error |',
        '| filtering_vs_imm | Separate filtering gains from IMM interaction gains |',
        '| example_forecasts | Concrete predictions versus the recorded path |',
        '| imm_model_probabilities | How the standard IMM weights change during observed motion |',
        '| separation_and_cpa | Causal-fit separation and recomputed 2 s CV CPA/TCPA |',
        '| envelope_shape_examples | Forward/rear bias, turn-side asymmetry and nested regions |',
        '| envelope_front_rear / envelope_left_right | Motion-driven extents and lateral retention over time |',
        '| envelope_risk_comparison / boundary_entry_windows | Experimental boundary proximity and predicted entry windows |',
        '',
        'PNG is convenient for slides; PDF/SVG preserve vector content for reports. '
        'Use one message per slide; the complete set is supporting evidence, not a proposed slide count.',
        '',
        '## Suggested footage and screenshots',
        '',
        '1. Record 15–20 s of the external-follow view with both vehicles visible, '
        'then a short vehicle-1 first-person clip. Explain that the GUI is replaying recorded motion with fresh rendering.',
        '2. Pause at a turn cue below, select CT, and capture the full GUI plus the envelope pane. '
        'Include predictor, envelope mode, timestamp and metre grid in the image.',
        '3. Record 10–15 s from before a turn through its exit with the stationary comparison pane visible. '
        'Show side expansion and slower contraction; keep the playback speed and scale fixed.',
        '4. At one paused timestamp, toggle Symmetric baseline / Directional motion and capture both. '
        'Do not compare screenshots from different timestamps or predictors as if only envelope logic changed.',
        '5. The live GUI does not yet offer IMM. Use the IMM probability plot and offline forecast examples '
        'for that discussion; do not describe a CV/CA/CT screen capture as an IMM demonstration.',
        '',
        'Use the same recording and settings as this pack. Capture native application images; '
        'do not resize the envelopes independently to make shapes look comparable.',
        '',
        '## Recording-specific cues',
        '',
    ]
    cues=[]
    if risk_samples:
        start=min(r['time_s'] for r in risk_samples)
        for row in examples:
            if 'issue_time_s' in row:
                stamp=row['issue_time_s']
                if start<=stamp<=max(r['time_s'] for r in risk_samples):
                    cues.append(dict(cue=f'Vehicle {row["vehicle"]}: {row["selection"]}',
                                     recorded_time_s=stamp,replay_offset_s=stamp-start))
        cv=[r for r in risk_samples if r['model']=='CV']
        closest=min(cv,key=lambda r:r['cv_cpa']['distance'])
        retained=max((r for r in risk_samples if r['model']=='CT'),
                     key=lambda r:max(max(v['lateral_retained_margin_m']) for v in r['directional']['per_vehicle']))
        for label,row in (('Minimum sampled causal-fit separation',closest),('CT: greatest retained lateral margin',retained)):
            cues.append(dict(cue=label,recorded_time_s=row['time_s'],replay_offset_s=row['time_s']-start))
        for cue in cues:
            guide.append(f'- {cue["cue"]}: recorded {cue["recorded_time_s"]:.2f} s; replay +{cue["replay_offset_s"]:.2f} s.')
    else:guide.append('Risk/video cues unavailable: insufficient common recording interval or prediction-only run.')
    guide+=['','## Claims and limits','',
        'These are descriptive results from one recorded simulated race. PX4 position estimates are the observed reference, '
        'not independent ground truth. Overlapping forecasts are correlated. The turn-rate grouping and IMM/envelope settings '
        'are experimental; no held-out validation, collision probability or calibrated advisory performance is claimed.',
        '',
        'CV/CA/CT retain the common quadratic-fit baseline; IMM uses persistent filtering. The separate filtered controls '
        'help distinguish those differences. Tracking references/waypoint checks are display context only.',
        '',
        'Prediction panels use each vehicle’s own valid lap interval. Pair-risk panels use the shared interval and a fixed '
        '2 s forecast, even when different horizons are requested for prediction plots. Counts therefore differ. '
        'Boundary-entry ticks count overlapping forecast windows, not distinct collision events.',
        '',
        'No warning accuracy, missed-conflict rate, pilot-response benefit or real-aircraft performance can be inferred '
        'from this benign race alone. Attitude and calibrated lateral uncertainty remain future work.',
        '',
        '## Optional evidence not present',
        '',
        *[f'- {item}' for item in summary['flight_evidence']['unavailable']],
        '',
        'All settings, source/input hashes and numerical metrics are in prediction_error_summary.json and risk_analysis/.',
    ]
    (output/'PRESENTATION_GUIDE.md').write_text('\n'.join(guide)+'\n')
    write_csv(output/'video_cues.csv',cues)
    return cues


def write_gallery(output,formats,generated_files):
    # Only files generated with requested formats are shown; all imagery is local.
    extension='png' if 'png' in formats else formats[0]
    figures=sorted(p for p in generated_files if p.parent==output and p.suffix==f'.{extension}')
    cards=[]
    for path in figures:
        title=html.escape(path.stem.replace('_',' '))
        preview=(f'<img loading="lazy" src="{path.name}" alt="{title}">' if extension in ('png','svg')
                 else f'<p>Open vector PDF</p>')
        cards.append(f'<article><h2>{title}</h2><a href="{path.name}">{preview}</a></article>')
    (output/'index.html').write_text(
        '<!doctype html><html><head><meta charset="utf-8"><title>Airspeeder evidence</title>'
        '<style>body{font:16px system-ui;background:#eef2f5;color:#172b3a;margin:30px}'
        'main{display:grid;grid-template-columns:repeat(auto-fit,minmax(430px,1fr));gap:20px}'
        'article{background:white;padding:16px;border-radius:12px}img{width:100%}h2{font-size:18px}'
        '</style></head><body><h1>Airspeeder presentation evidence</h1>'
        '<p>Single recorded simulated race · experimental research settings · '
        '<a href="PRESENTATION_GUIDE.md">Figure and footage guide</a></p><main>'+
        ''.join(cards)+'</main></body></html>')
    return [p.name for p in figures]


def run(args):
    args.output.mkdir(parents=True,exist_ok=True)
    before={p:(p.stat().st_mtime_ns,p.stat().st_size) for p in args.output.rglob('*') if p.is_file()}
    folder,paths=find_race(args.race)
    streams=[load(path) for path in paths]
    settings_path=getattr(args,'imm_settings',None)
    settings=IMMSettings(**json.loads(settings_path.read_text())) if settings_path else IMMSettings()
    rows=[];coverage=[];probabilities=[];filtered_rows=[]
    for vehicle,(times,positions) in enumerate(streams,1):
        diagnostics={}
        evaluated,skipped=evaluate(times,positions,args.horizons,args.interval_s,
                                   args.history_s,args.max_gap_s,settings,diagnostics)
        if not evaluated:
            raise ValueError(f'No valid evaluation windows for vehicle {vehicle}.')
        rows.extend(dict(vehicle=vehicle,**row) for row in evaluated)
        probabilities.extend(dict(vehicle=vehicle,**row) for row in diagnostics['probabilities'])
        filtered_rows.extend(dict(vehicle=vehicle,**row) for row in diagnostics['filtered_rows'])
        coverage.append(dict(vehicle=vehicle,lap_log_duration_s=float(times[-1]-times[0]),
                             accepted_windows=len(evaluated)//(len(ANALYSIS_MODELS)*len(args.horizons)),
                             skipped_windows=skipped,imm_resets=diagnostics['resets'],
                             imm_processing_seconds=diagnostics['processing_seconds']))
    color_max=args.color_max_m or max(float(np.percentile([r['error_m'] for r in rows],99)),1e-6)
    args.output.mkdir(parents=True,exist_ok=True)
    write_csv(args.output/'prediction_error_samples.csv',rows)
    write_csv(args.output/'imm_model_probabilities.csv',probabilities)
    write_csv(args.output/'filtered_prediction_errors.csv',filtered_rows)
    summary=dict(recording=str(folder.resolve()),models=list(ANALYSIS_MODELS),horizons_s=args.horizons,
                 imm_settings=asdict(settings),imm_initial_probabilities=[1/3]*3,
                 filtered_prediction_errors=statistics(filtered_rows),
                 history_s=args.history_s,interval_s=args.interval_s,max_gap_s=args.max_gap_s,
                 ct_speed_floor_mps=CT_SPEED_FLOOR_MPS,coverage=coverage,
                 color_scale=dict(minimum_m=0.,maximum_m=color_max,
                     rule='user supplied' if args.color_max_m else 'pooled 99th percentile',
                     saturated_samples=sum(r['error_m']>color_max for r in rows)),
                 prediction_errors=statistics(rows),
                 input_sha256={str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
                 source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
                     (Path(__file__),Path(__file__).with_name('risk_baseline.py'),
                      Path(__file__).with_name('replay_risk_baseline.py'),
                      Path(__file__).with_name('imm_predictor.py'))},
                 limitations=[
                     'Observed PX4 positions are the reference, not independent physical ground truth.',
                     'Map colour belongs to forecast issue location; error is 3D Euclidean target-time position error.',
                     'Green/red indicate relative error magnitude, not correct/incorrect or advisory safety thresholds.',
                     'The initial history and final maximum-horizon intervals cannot be scored.',
                     'All models and horizons use identical valid issue times per vehicle; vehicle laps have separate time origins.',
                     'CV/CA/CT use the causal quadratic fit; IMM is a persistent position-observation EKF bank. Separate filtered-model controls use the same initialisation/noise but no interaction.',
                     'IMM uses equal initial weights, continuous-time symmetric Markov transitions and Gaussian innovation likelihoods; noise settings are untuned experimental assumptions.',
                     'IMM forecasts use predict-only Markov transitions and interaction at configurable substeps, with no future observations or likelihoods.',
                     'IMM covariance is uncalibrated and not yet used to resize safety envelopes or assign collision probabilities.',
                     'IMM is currently an offline analysis model; the dashboard and risk replay retain CV/CA/CT.',
                     'Missing history/truth brackets drop the entire issue window; grey track has no implied zero error.',
                     'Colour saturation affects display only; CSV, statistics and time plots retain full errors.',
                     'Overlapping forecasts are correlated; these are descriptive single-recording results.',
                     'No maneuver labels, held-out evaluation or uncertainty calibration are inferred from these maps.'])
    render(rows,streams,args.horizons,args.output,args.formats,args.dpi,color_max,args.max_gap_s)
    render_probabilities(probabilities,args.output,args.formats,args.dpi)
    threshold=getattr(args,'turn_threshold_deg_s',3.)
    groups,examples=render_prediction_comparisons(rows,filtered_rows,streams,args.horizons,
        args.output,args.formats,args.dpi,threshold,args.max_gap_s)
    flight,extra_inputs=render_flight_evidence(paths,streams,rows,args.output,args.formats,args.dpi,max(args.horizons),args.max_gap_s)
    summary.update(turn_group_threshold_deg_s=threshold,turn_group_metrics=groups,forecast_examples=examples,
                   flight_evidence=flight)
    risk_samples=[];summary['risk_analysis']=None
    risk_path=getattr(args,'risk_settings',ROOT/'simulation/replay/risk_view.json')
    if not getattr(args,'prediction_only',False):
        risk_settings=json.loads(risk_path.read_text())
        risk_report,risk_samples,reason=analyse_risk_pack(paths,args,risk_settings)
        summary['risk_analysis']=dict(settings=risk_settings,report=risk_report,unavailable_reason=reason)
        extra_inputs.append(risk_path)
        if risk_samples:
            render_risk_evidence(risk_samples,args.output,args.formats,args.dpi,args.interval_s)
            summary['envelope_examples']=render_envelope_snapshots(risk_samples,args.output,args.formats,args.dpi)
    else:summary['risk_analysis']=dict(unavailable_reason='Prediction-only run requested')
    extra_inputs.append(folder/'summary.json')
    if settings_path:extra_inputs.append(settings_path)
    summary['input_sha256'].update({str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in extra_inputs})
    summary['source_sha256']['directional_envelope.py']=hashlib.sha256(
        (ROOT/'scripts/directional_envelope.py').read_bytes()).hexdigest()
    summary['source_sha256']['cpa.py']=hashlib.sha256(
        (ROOT/'src/airspeeder_core/airspeeder_core/cpa.py').read_bytes()).hexdigest()
    git=subprocess.run(['git','rev-parse','HEAD'],cwd=ROOT,capture_output=True,text=True)
    dirty=subprocess.run(['git','status','--porcelain'],cwd=ROOT,capture_output=True,text=True)
    summary['provenance']=dict(git_commit=git.stdout.strip() if git.returncode==0 else None,
        working_tree_dirty=bool(dirty.stdout.strip()) if dirty.returncode==0 else None,
        python=platform.python_version(),numpy=np.__version__,matplotlib=matplotlib.__version__,
        platform=platform.platform(),formats=args.formats,dpi=args.dpi)
    summary['video_cues']=write_presentation_guide(args.output,summary,examples,risk_samples)
    (args.output/'prediction_error_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    generated=[p for p in args.output.rglob('*') if p.is_file() and
               (p not in before or (p.stat().st_mtime_ns,p.stat().st_size)!=before[p])]
    summary['figures']=write_gallery(args.output,args.formats,generated)
    (args.output/'prediction_error_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    generated=[p for p in args.output.rglob('*') if p.is_file() and p.name!='artifact_manifest.json' and
               (p not in before or (p.stat().st_mtime_ns,p.stat().st_size)!=before[p])]
    (args.output/'artifact_manifest.json').write_text(json.dumps(dict(
        files={str(p.relative_to(args.output)):dict(bytes=p.stat().st_size,
            sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in sorted(generated)}),indent=2)+'\n')
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--race',type=Path,help='Completed race folder; defaults to latest completed race')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--horizons',type=float,nargs='+',default=[.5,1.,1.5,2.])
    parser.add_argument('--interval-s',type=float,default=.5)
    parser.add_argument('--history-s',type=float,default=.5)
    parser.add_argument('--max-gap-s',type=float,default=.15)
    parser.add_argument('--color-max-m',type=float,help='Fixed shared colour maximum, useful across recordings')
    parser.add_argument('--formats',nargs='+',choices=['png','pdf','svg'],default=['png','pdf'])
    parser.add_argument('--dpi',type=int,default=220)
    parser.add_argument('--imm-settings',type=Path,help='JSON overrides for documented experimental IMM settings')
    parser.add_argument('--risk-settings',type=Path,default=ROOT/'simulation/replay/risk_view.json')
    parser.add_argument('--prediction-only',action='store_true',help='Skip pair-risk/envelope stage')
    parser.add_argument('--turn-threshold-deg-s',type=float,default=3.,
                        help='Descriptive low/high turn-rate split, not an advisory threshold')
    args=parser.parse_args()
    positive=args.horizons+[args.interval_s,args.history_s,args.max_gap_s,args.turn_threshold_deg_s]
    if args.color_max_m is not None:positive.append(args.color_max_m)
    if any(not np.isfinite(x) or x<=0 for x in positive) or args.dpi<=0:
        parser.error('Horizons, intervals, colour maximum and DPI must be positive and finite.')
    args.horizons=sorted(set(args.horizons));args.formats=list(dict.fromkeys(args.formats))
    try:
        summary=run(args)
    except (ValueError,KeyError,TypeError,FileNotFoundError) as exc:
        parser.error(str(exc))
    print(json.dumps(dict(output=str(args.output.resolve()),coverage=summary['coverage'],
                          color_scale=summary['color_scale']),indent=2))


if __name__=='__main__':main()
