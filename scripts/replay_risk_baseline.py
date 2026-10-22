#!/usr/bin/env python3
"""Replay two recorded position streams without reading flight-plan settings."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from risk_baseline import MODELS, CT_SPEED_FLOOR_MPS, state_from_history, predict, observed_at, pair_risk, heading_envelope
from directional_envelope import LateralSmoother, directional_envelope


def load(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    times = np.array([float(r['timestamp_sample_us'])/1e6 for r in rows])
    positions = np.array([[float(r[f'est_world_{axis}_m']) for axis in 'xyz'] for r in rows])
    if len(times) < 5 or not np.isfinite(times).all() or not np.isfinite(positions).all():
        raise ValueError(f'Invalid or insufficient telemetry: {path}')
    if np.any(np.diff(times) <= 0):
        raise ValueError(f'Timestamps must increase strictly: {path}')
    return times, positions


def run(args):
    streams = [load(p) for p in args.positions]
    horizons = np.array([0.5,1.,1.5,2.])
    offsets = np.linspace(0,2,41)
    errors = {(model,n,h): [] for model in MODELS for n in (1,2) for h in horizons}
    samples, timings = [], []
    predictor_timings = {model: [] for model in MODELS}
    lateral_smoothers={model:LateralSmoother() for model in MODELS}
    skipped = 0
    start = max(t[0] for t,p in streams)+args.history_s
    stop = min(t[-1] for t,p in streams)-2.
    for now in np.arange(start,stop,args.interval_s):
        states = [state_from_history(t,p,now,args.history_s,args.max_gap_s) for t,p in streams]
        actual = [observed_at(t,p,now+horizons,args.max_gap_s) for t,p in streams]
        if any(s is None for s in states) or any(p is None for p in actual):
            skipped += 1
            continue
        for model in MODELS:
            before_predict = time.perf_counter()
            forecasts = [predict(state,horizons,model) for state in states]
            predictor_timings[model].append((time.perf_counter()-before_predict)*1000)
            for n, (forecast, truth) in enumerate(zip(forecasts,actual),1):
                residuals = np.linalg.norm(forecast-truth,axis=1)
                for h,e in zip(horizons,residuals):
                    errors[model,n,h].append(float(e))
            before = time.perf_counter()
            risk = pair_risk(states,offsets,model,args.pair_clearance_m,
                             args.response_s,args.uncertainty_growth_mps)
            risk['heading_aware'] = heading_envelope(
                states,offsets,model,
                (args.pair_clearance_m,
                 args.pair_lateral_clearance_m or args.pair_clearance_m,
                 args.pair_vertical_clearance_m or args.pair_clearance_m),
                args.response_s,args.uncertainty_growth_mps,args.heading_speed_floor_mps)
            risk['directional'] = directional_envelope(states,offsets,model,
                (args.pair_clearance_m,args.pair_lateral_clearance_m or args.pair_clearance_m,
                 args.pair_vertical_clearance_m or args.pair_clearance_m),
                args.forward_time_s,args.rear_time_s,args.uncertainty_growth_mps,args.heading_speed_floor_mps,
                lateral_s=args.lateral_time_s,lateral_uncertainty_m=args.lateral_uncertainty_m,
                lateral_release_s=args.lateral_release_s,smoother=lateral_smoothers[model],
                issue_time_s=float(now),smoothing_max_gap_s=args.lateral_smoothing_max_gap_s)
            timings.append((time.perf_counter()-before)*1000)
            samples.append(dict(time_s=float(now),model=model,**risk))
    if not samples:
        raise ValueError('No valid evaluation windows.')
    args.output.mkdir(parents=True,exist_ok=True)
    with (args.output/'risk_samples.jsonl').open('w') as stream:
        for row in samples:
            stream.write(json.dumps(row,allow_nan=False)+'\n')
    statistics = []
    for (model,n,h), values in errors.items():
        a = np.array(values)
        statistics.append(dict(model=model,vehicle=n,horizon_s=h,count=len(a),
                               rmse_m=float(np.sqrt(np.mean(a*a))),
                               mae_position_norm_m=float(np.mean(a)),
                               p95_m=float(np.percentile(a,95)),maximum_m=float(max(a))))
    report = dict(
        inputs=[dict(path=str(p.resolve()),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                for p in args.positions],
        configuration={k:v for k,v in vars(args).items() if k not in ('positions','output')},
        horizons_s=horizons.tolist(),prediction_path_step_s=0.05,
        source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in (Path(__file__),Path(__file__).with_name('risk_baseline.py'),
                                 Path(__file__).with_name('directional_envelope.py'))},
        models=list(MODELS),ct_speed_floor_mps=CT_SPEED_FLOOR_MPS,
        predictor_pair_runtime_ms={model:dict(mean=float(np.mean(values)),
            p95=float(np.percentile(values,95)),maximum=float(max(values)))
            for model,values in predictor_timings.items()},
        accepted_windows=len(samples)//len(MODELS),skipped_windows=skipped,prediction_errors=statistics,
        lateral_smoothing_effect={model:dict(
            earlier_or_additional_entries=int(sum(
                row['directional']['first_entry_s'] is not None and
                (row['directional']['raw_first_entry_s'] is None or
                 row['directional']['first_entry_s']<row['directional']['raw_first_entry_s']-1e-8)
                for row in samples if row['model']==model)),
            delayed_or_lost_entries=int(sum(
                row['directional']['raw_first_entry_s'] is not None and
                (row['directional']['first_entry_s'] is None or
                 row['directional']['first_entry_s']>row['directional']['raw_first_entry_s']+1e-8)
                for row in samples if row['model']==model)),
            maximum_retained_lateral_margin_m=max(
                max(vehicle['lateral_retained_margin_m'])
                for row in samples if row['model']==model for vehicle in row['directional']['per_vehicle']))
            for model in MODELS},
        risk_runtime_ms=dict(mean=float(np.mean(timings)),p95=float(np.percentile(timings,95)),
                             maximum=float(max(timings))),
        predicted_breach_windows={model:{envelope:sum(
            row[envelope]['first_entry_s'] is not None for row in samples if row['model']==model)
            for envelope in ('fixed','dynamic','heading_aware','directional')} for model in MODELS},
        limitations=[
            'Recorded PX4 position estimates are the observed reference, not independent physical ground truth.',
            'Causal quadratic position fit supplies shared velocity and acceleration inputs; no future samples or route targets.',
            'Envelope parameters are uncalibrated experimental settings; no collision probability or pilot-response claim.',
            'No uncertainty calibration, collision-volume labels, warning thresholds or flight-control coupling.',
            'CA/CT envelope checks use piecewise-linear 0.05 s segments.',
            'Directional envelopes are asymmetric pair-displacement ellipsoid approximations, not swept aircraft volumes; course/shape evolve along causal forecasts and use no roll/pitch measurements.',
            'CT uses constant horizontal turn rate and speed with vertical CV; below 0.5 m/s horizontal speed it falls back to CV. This estimator threshold is experimental, not calibrated.',
            'Heading envelopes use measured motion direction, frozen at issue; below the speed floor use an isotropic fallback.',
            'Heading clearance is dimensionless scaled distance minus one, not Euclidean metres.',
            'Changing-axis heading paths are piecewise linear in scaled coordinates; not exact continuous ellipsoid motion.',
            'Pair-displacement ellipsoids are experimental decision boundaries, not exact Minkowski sums of vehicle volumes.',
            'Position error metrics use Euclidean position-error norms. Risk runtime covers risk calculation only; predictor_pair_runtime_ms times two vehicle forecasts, excluding the common state fit. These are host timings, not deadline guarantees.'])
    (args.output/'baseline_report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('positions',type=Path,nargs=2)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--pair-clearance-m',type=float,required=True,
                        help='Experimental combined pair clearance, independent of race gap')
    parser.add_argument('--response-s',type=float,required=True,
                        help='Experimental closing-speed allowance, not measured pilot response')
    parser.add_argument('--uncertainty-growth-mps',type=float,default=0.)
    parser.add_argument('--pair-lateral-clearance-m',type=float,
                        help='Combined lateral pair semi-axis; defaults to pair clearance')
    parser.add_argument('--pair-vertical-clearance-m',type=float,
                        help='Combined vertical pair semi-axis; defaults to pair clearance')
    parser.add_argument('--heading-speed-floor-mps',type=float,default=0.5,
                        help='Experimental threshold below which track heading is treated as undefined')
    parser.add_argument('--forward-time-s',type=float,default=.5)
    parser.add_argument('--rear-time-s',type=float,default=.1)
    parser.add_argument('--lateral-time-s',type=float,default=1.)
    parser.add_argument('--lateral-uncertainty-m',type=float,nargs=2,default=[0.,0.],metavar=('LEFT','RIGHT'))
    parser.add_argument('--lateral-release-s',type=float,default=1.)
    parser.add_argument('--lateral-smoothing-max-gap-s',type=float,default=.75)
    parser.add_argument('--history-s',type=float,default=0.5)
    parser.add_argument('--interval-s',type=float,default=0.5)
    parser.add_argument('--max-gap-s',type=float,default=0.15)
    args = parser.parse_args()
    positive = (args.pair_clearance_m,args.history_s,args.interval_s,args.max_gap_s,
                args.heading_speed_floor_mps,args.lateral_smoothing_max_gap_s) + tuple(x for x in
                (args.pair_lateral_clearance_m,args.pair_vertical_clearance_m) if x is not None)
    nonnegative = (args.response_s,args.uncertainty_growth_mps,args.forward_time_s,args.rear_time_s,
                   args.lateral_time_s,args.lateral_release_s,*args.lateral_uncertainty_m)
    if args.rear_time_s>args.forward_time_s:parser.error('Rear allowance must not exceed forward allowance.')
    if any(not np.isfinite(x) or x <= 0 for x in positive) or any(
            not np.isfinite(x) or x < 0 for x in nonnegative):
        parser.error('Lengths/intervals must be positive; response and uncertainty must be nonnegative and finite.')
    report = run(args)
    print(json.dumps({k:report[k] for k in
                     ('accepted_windows','skipped_windows','predicted_breach_windows','risk_runtime_ms')},indent=2))


if __name__ == '__main__':
    main()
