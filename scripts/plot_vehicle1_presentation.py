#!/usr/bin/env python3
"""Replot an existing evidence pack for Vehicle 1, at a fixed 2 s horizon.

No predictor, risk, controller or original-pack settings are changed. Envelope
snapshots preserve their original shaping allowances (not a new 2 s allowance).
"""
import argparse
import csv
import hashlib
import html
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize, LinearSegmentedColormap
import numpy as np

from plot_prediction_errors import (ANALYSIS_MODELS, MODEL_COLORS, statistics,
    grouped_statistics, save_figure, load, break_gaps, write_csv)

VEHICLE = 1
HORIZON = 2.0
STEMS = ('accuracy_at_2s', 'accuracy_by_turn_rate', 'error_vs_speed',
         'prediction_error_over_time', 'lap_error_map_2s',
         'example_forecasts', 'envelope_shape_examples')


def selected_rows(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    selected = []
    for row in rows:
        if int(row['vehicle']) != VEHICLE or float(row['horizon_s']) != HORIZON:
            continue
        parsed = {}
        for key, value in row.items():
            if value == '':
                parsed[key] = None
            elif key == 'model':
                parsed[key] = value
            elif value in ('True', 'False'):
                parsed[key] = value == 'True'
            else:
                parsed[key] = float(value)
        parsed['vehicle'] = VEHICLE
        selected.append(parsed)
    expected = set(ANALYSIS_MODELS)
    if {r['model'] for r in selected} != expected:
        raise ValueError('Vehicle 1 at 2 s must contain CV, CA, CT and IMM.')
    issue_times = [{r['issue_time_s'] for r in selected if r['model'] == m} for m in ANALYSIS_MODELS]
    if not all(t == issue_times[0] for t in issue_times):
        raise ValueError('Models must use matched forecast issue times.')
    for model, times in zip(ANALYSIS_MODELS, issue_times):
        if sum(r['model'] == model for r in selected) != len(times):
            raise ValueError('Duplicate forecast issue time.')
    return selected


def run(args):
    source = args.input.expanduser().resolve()
    output = args.output.expanduser().resolve()
    if output == source or source in output.parents or output in source.parents:
        raise ValueError('Use a separate output folder outside the source evidence folder.')
    summary_path = source / 'prediction_error_summary.json'
    sample_path = source / 'prediction_error_samples.csv'
    risk_path = source / 'risk_analysis/risk_samples.jsonl'
    summary = json.loads(summary_path.read_text())
    rows = selected_rows(sample_path)
    stats = statistics(rows)
    groups = grouped_statistics(rows, summary['turn_group_threshold_deg_s'])
    recording = Path(summary['recording'])
    race = json.loads((recording / 'summary.json').read_text())
    position_path = Path(race['vehicle_logs'][0]) / 'positions.csv'
    times, positions = load(position_path)
    with risk_path.open() as stream:
        samples = [r for line in stream if (r := json.loads(line))['model'] == 'CT']
    if not samples:
        raise ValueError('CT envelope samples are missing from the source pack.')
    output.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.size': 14, 'axes.titlesize': 17, 'axes.labelsize': 14,
                         'legend.fontsize': 12, 'figure.titlesize': 20})

    def figure(ncols=1, size=(12, 6.5)):
        fig, axes = plt.subplots(1, ncols, figsize=size, squeeze=False, layout='constrained')
        for ax in axes.flat:
            ax.grid(alpha=.2)
            ax.set_axisbelow(True)
        return fig, axes[0]

    def save(fig, stem):
        save_figure(fig, output, stem, args.formats, args.dpi)

    fig, axes = figure(2, (13, 6))
    for ax, key, label in zip(axes, ('rmse_m', 'p95_m'), ('RMSE', '95th percentile')):
        values = [next(s[key] for s in stats if s['model'] == m) for m in ANALYSIS_MODELS]
        bars = ax.bar(ANALYSIS_MODELS, values, color=[MODEL_COLORS[m] for m in ANALYSIS_MODELS])
        ax.bar_label(bars, fmt='%.2f m', padding=5)
        ax.set(ylabel='3D position error (m)', title=label, ylim=(0, max(values)*1.22))
    fig.suptitle('Vehicle 1 · model accuracy at 2 seconds ahead')
    save(fig, 'accuracy_at_2s')

    fig, (ax,) = figure()
    locations = np.arange(2)
    for j, model in enumerate(ANALYSIS_MODELS):
        values = [next((g['rmse_m'] for g in groups if g['model'] == model and g['turn_group'] == name), np.nan)
                  for name in ('Low turn rate', 'High turn rate')]
        bars = ax.bar(locations+(j-1.5)*.19, values, width=.19,
                      label=model, color=MODEL_COLORS[model])
        ax.bar_label(bars, fmt='%.2f', padding=4, fontsize=11)
    counts = [next((g['count'] for g in groups if g['model'] == 'CV' and g['turn_group'] == name), 0)
              for name in ('Low turn rate', 'High turn rate')]
    ax.set_xticks(locations, [f'{name}\nn={n} forecasts per model' for name, n in zip(('Low turn rate', 'High turn rate'), counts)])
    ax.set_ylabel('3D position RMSE (m)'); ax.margins(y=.25); ax.legend(ncol=4)
    threshold = summary['turn_group_threshold_deg_s']
    fig.suptitle(f'Vehicle 1 · 2-second error by motion group\nEstimated turn-rate split: {threshold:g}°/s; moving samples only')
    save(fig, 'accuracy_by_turn_rate')

    for stem, key, xlabel in [('error_vs_speed', 'issue_horizontal_speed_mps', 'Estimated horizontal speed at forecast issue (m/s)'),
                             ('prediction_error_over_time', 'lap_elapsed_s', 'Time since lap log start (s)')]:
        fig, (ax,) = figure()
        for model in ANALYSIS_MODELS:
            selected = [r for r in rows if r['model'] == model]
            ax.scatter([r[key] for r in selected], [r['error_m'] for r in selected],
                       s=15, alpha=.55, color=MODEL_COLORS[model], label=model)
        ax.set(xlabel=xlabel, ylabel='3D position error (m)', ylim=(0, max(r['error_m'] for r in rows)*1.06))
        ax.legend(ncol=4)
        title = 'Prediction error versus speed' if stem == 'error_vs_speed' else 'Prediction error over one recorded lap'
        subtitle = 'Descriptive association; speed and turning are not independently controlled' if stem == 'error_vs_speed' else 'Matched issue times across models; full error range'
        fig.suptitle(f'Vehicle 1 · {title} · 2 seconds ahead\n{subtitle}')
        save(fig, stem)

    color_max = summary['color_scale']['maximum_m']
    cmap = LinearSegmentedColormap.from_list('error', ['#16865b', '#f2ca4d', '#c52635'])
    fig, axes = figure(4, (16, 6))
    _, context = break_gaps(times, positions, summary['max_gap_s'])
    for ax, model in zip(axes, ANALYSIS_MODELS):
        selected = [r for r in rows if r['model'] == model]
        ax.plot(context[:, 0], context[:, 1], color='.8', lw=2, zorder=0)
        scatter = ax.scatter([r['issue_x_m'] for r in selected], [r['issue_y_m'] for r in selected],
                             c=[r['error_m'] for r in selected], cmap=cmap,
                             norm=Normalize(0, color_max), s=15)
        ax.set(title=model, xlabel='World X (m)', ylabel='World Y (m)')
        ax.set_aspect('equal')
    fig.colorbar(scatter, ax=list(axes), shrink=.8, extend='max',
                 label=f'3D position error (m); colour saturates at {color_max:.2f} m')
    fig.suptitle('Vehicle 1 · prediction error along the lap · 2 seconds ahead\nColour at forecast issue location; original gallery colour scale retained')
    save(fig, 'lap_error_map_2s')

    candidates = [r for r in rows if r['model'] == 'CV' and r['issue_horizontal_speed_mps'] >= .5]
    if not candidates:
        raise ValueError('No moving forecasts available for motion examples.')
    examples = [('Lowest turn rate', min(candidates, key=lambda r:(abs(r['causal_fit_turn_rate_rad_s']), -r['issue_horizontal_speed_mps']))),
                ('Highest turn rate', max(candidates, key=lambda r:abs(r['causal_fit_turn_rate_rad_s'])))]
    fig, axes = figure(2, (14, 6.5))
    for ax, (label, chosen) in zip(axes, examples):
        stamp = chosen['issue_time_s']; origin = np.array([chosen['issue_x_m'], chosen['issue_y_m']])
        mask = (times > stamp) & (times < stamp+HORIZON)
        endpoint = np.array([chosen['observed_x_m'], chosen['observed_y_m']])-origin
        trace = np.vstack(([0, 0], positions[mask, :2]-origin, endpoint))
        trace_times = np.r_[stamp, times[mask], stamp+HORIZON]
        _, trace = break_gaps(trace_times, trace, summary['max_gap_s'])
        ax.plot(trace[:, 0], trace[:, 1], color='.15', lw=2.5, label='Recorded path over 2 s')
        for model in ANALYSIS_MODELS:
            r = next(r for r in rows if r['model'] == model and r['issue_time_s'] == stamp)
            point = np.array([r['predicted_x_m'], r['predicted_y_m']])-origin
            ax.scatter(*point, s=65, color=MODEL_COLORS[model], label=f'{model}: 2 s endpoint', zorder=4)
        ax.scatter(0, 0, marker='*', s=110, color='black', label='Forecast issue location', zorder=5)
        ax.scatter(*endpoint, marker='x', s=80, color='black', label='Observed 2 s endpoint', zorder=6)
        ax.set(title=f'{label} · lap +{chosen["lap_elapsed_s"]:.1f} s', xlabel='World X offset (m)', ylabel='World Y offset (m)')
        ax.set_aspect('equal', adjustable='datalim')
    axes[0].legend(fontsize=10)
    fig.suptitle('Vehicle 1 · example forecasts at 2 seconds ahead\nExamples selected by motion, not prediction error; markers are endpoints')
    save(fig, 'example_forecasts')

    def extents(row):
        return row['directional']['per_vehicle'][0]['issue_extents_m']
    moving = [r for r in samples if not r['directional']['per_vehicle'][0]['isotropic_fallback']] or samples
    front_threshold = np.percentile([extents(r)[0] for r in moving], 75)
    fast = [r for r in moving if extents(r)[0] >= front_threshold]
    shapes = [('Fast, low-asymmetry sample', min(fast, key=lambda r:(abs(extents(r)[2]-extents(r)[3]), -extents(r)[0]))),
              ('Greatest lateral asymmetry', max(samples, key=lambda r:abs(extents(r)[2]-extents(r)[3])))]
    fig, axes = figure(2, (12, 7))
    theta = np.linspace(0, 2*np.pi, 241); bounds = []
    for ax, (label, row) in zip(axes, shapes):
        e = extents(row); sym = row['heading_aware']['per_vehicle'][0]['issue_semi_axes_m']
        x = np.cos(theta)*np.where(np.cos(theta)>=0, e[0], e[1])
        y = np.sin(theta)*np.where(np.sin(theta)>=0, e[2], e[3])
        for fraction in (.25, .5, 1.):
            ax.fill(-fraction*y, fraction*x, color=MODEL_COLORS['IMM'], alpha=.09)
            ax.plot(-fraction*y, fraction*x, color=MODEL_COLORS['IMM'], lw=1)
        ax.plot(-sym[1]*np.sin(theta), sym[0]*np.cos(theta), '--', color=MODEL_COLORS['CV'], label='Symmetric baseline')
        ax.plot(-y, x, color=MODEL_COLORS['IMM'], lw=2, label='Directional + retention')
        ax.scatter(0, 0, marker='^', s=65, color='.15', label='Vehicle location')
        ax.set(title=f'{label}\nRecorded time {row["time_s"]:.2f} s', xlabel='Right of movement (m)', ylabel='Ahead of movement (m)')
        ax.set_aspect('equal', adjustable='box')
        bounds.append((max(e[2], e[3], sym[1]), max(e[0], sym[0]), max(e[1], sym[0])))
    for ax in axes:
        ax.set_xlim(-1.15*max(b[0] for b in bounds), 1.15*max(b[0] for b in bounds))
        ax.set_ylim(-1.15*max(b[2] for b in bounds), 1.15*max(b[1] for b in bounds))
    fig.legend(*axes[0].get_legend_handles_labels(), loc='lower center', bbox_to_anchor=(.5, -.07), ncol=3, fontsize=12)
    fig.suptitle('Vehicle 1 · CT safety-envelope examples\n25/50/100% layers; original shaping settings; pair boundaries, not aircraft volumes')
    save(fig, 'envelope_shape_examples')

    write_csv(output/'prediction_metrics.csv', stats)
    write_csv(output/'turn_group_metrics.csv', groups)
    write_csv(output/'prediction_error_samples.csv', rows)
    inputs = [summary_path, sample_path, risk_path, position_path, recording/'summary.json']
    metadata = dict(vehicle=VEHICLE, horizon_s=HORIZON, source_pack=str(source), recording=str(recording),
        forecasts_per_model={m:sum(r['model']==m for r in rows) for m in ANALYSIS_MODELS},
        prediction_errors=stats, color_scale=summary['color_scale'],
        envelope_settings=summary['risk_analysis']['settings'],
        forecast_examples=[dict(selection=label, issue_time_s=r['issue_time_s']) for label,r in examples],
        envelope_examples=[dict(selection=label, time_s=r['time_s'], extents_m=extents(r)) for label,r in shapes],
        limitations=['Presentation subset: Vehicle 1, 2 s only. Other horizons/vehicles are not evaluated here.',
          'Overlapping forecast windows are correlated. One simulated recording; no held-out safety claim.',
          'Error is 3D versus later PX4 estimates; the forecast example is a horizontal projection.',
          'Envelope shapes retain original settings and the original pair context, including Vehicle 2 telemetry.'],
        input_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs},
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (output/'analysis_summary.json').write_text(json.dumps(metadata, indent=2, allow_nan=False)+'\n')
    preview_format = next((ext for ext in ('png', 'svg') if ext in args.formats), None)
    cards = []
    for stem in STEMS:
        title = html.escape(stem.replace('_', ' '))
        preview = ''
        if preview_format:
            name = f'{stem}.{preview_format}'
            preview = f'<a href="{name}"><img loading="lazy" src="{name}" alt="{title}"></a>'
        links = ' | '.join(f'<a href="{stem}.{ext}">{ext.upper()}</a>' for ext in args.formats)
        cards.append(f'<article><h2>{title}</h2>{preview}<p>{links}</p></article>')
    (output/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>Vehicle 1 · 2 s presentation plots</title><style>body{font:18px system-ui;max-width:1300px;margin:30px auto;background:#f5f7f6;color:#172322}article{background:white;padding:24px;margin:24px 0}img{max-width:100%}a{color:#167c5a}</style><h1>Vehicle 1 · 2-second prediction analysis</h1><p>Presentation subset of the recorded race. Envelope shaping settings are unchanged. See analysis_summary.json for provenance and limitations.</p>'+''.join(cards))
    print(json.dumps(dict(output=str(output), figures=len(STEMS), forecasts_per_model=metadata['forecasts_per_model']), indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, default=Path.home()/'.ros/airspeeder/presentation_evidence_my_run', help='Existing full evidence pack')
    parser.add_argument('--output', type=Path, default=Path.home()/'.ros/airspeeder/presentation_vehicle1_2s')
    parser.add_argument('--formats', nargs='+', choices=['png', 'pdf', 'svg'], default=['png', 'pdf', 'svg'])
    parser.add_argument('--dpi', type=int, default=220)
    args = parser.parse_args()
    if args.dpi <= 0:
        parser.error('DPI must be positive.')
    try:
        run(args)
    except (ValueError, KeyError, FileNotFoundError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
