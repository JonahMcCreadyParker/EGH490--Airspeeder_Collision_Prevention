#!/usr/bin/env python3
"""Export lap prediction-error maps and time histories from recorded telemetry.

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

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize, LinearSegmentedColormap
import numpy as np

from replay_risk_baseline import load
from risk_baseline import (MODELS, CT_SPEED_FLOOR_MPS, coordinated_turn_rate,
                           observed_at, predict, state_from_history)
from imm_predictor import IMMSettings, RecordedIMM

ANALYSIS_MODELS=MODELS+('IMM',)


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


def render(rows,streams,horizons,output,formats,dpi,color_max):
    cmap=LinearSegmentedColormap.from_list('error_green_red',
                                          ['#16885b','#d9d65c','#f4a340','#c52e36'])
    norm=Normalize(0,color_max,clip=True)
    for horizon in horizons:
        fig,axes=plt.subplots(len(streams),len(ANALYSIS_MODELS),figsize=(17,4.7*len(streams)),
                              squeeze=False,layout='constrained')
        for vehicle,(_,positions) in enumerate(streams,1):
            for column,model in enumerate(ANALYSIS_MODELS):
                ax=axes[vehicle-1,column]
                selected=[r for r in rows if r['vehicle']==vehicle
                          and r['model']==model and r['horizon_s']==horizon]
                ax.plot(positions[:,0],positions[:,1],color='.83',lw=2,zorder=1)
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


def run(args):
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
    (args.output/'prediction_error_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    render(rows,streams,args.horizons,args.output,args.formats,args.dpi,color_max)
    render_probabilities(probabilities,args.output,args.formats,args.dpi)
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
    args=parser.parse_args()
    positive=args.horizons+[args.interval_s,args.history_s,args.max_gap_s]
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
