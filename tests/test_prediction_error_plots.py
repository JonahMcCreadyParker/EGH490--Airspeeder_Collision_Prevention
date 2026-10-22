"""Check scoring fairness, causal inputs and reproducible analysis exports."""
import argparse
import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from plot_prediction_errors import evaluate, run


class PredictionPlotTests(unittest.TestCase):
    def test_constant_velocity_and_identical_model_horizon_coverage(self):
        t=np.arange(0.,5.01,.05)
        p=np.column_stack((10*t,3*t,t))
        rows,skipped=evaluate(t,p,[.5,1.,2.])
        self.assertEqual(skipped,0)
        self.assertLess(max(r['error_m'] for r in rows),1e-10)
        keys={(r['model'],r['horizon_s']) for r in rows}
        issue_sets=[{r['issue_time_s'] for r in rows if (r['model'],r['horizon_s'])==key}
                    for key in keys]
        self.assertTrue(all(stamps==issue_sets[0] for stamps in issue_sets))
        self.assertEqual(len(keys),12)

    def test_future_changes_affect_score_but_not_issued_prediction(self):
        t=np.arange(0.,4.01,.05);p=np.column_stack((10*t,0*t,0*t))
        before,_=evaluate(t,p,[1.])
        changed=p.copy();changed[t>.5,1]=100.
        after,_=evaluate(t,changed,[1.])
        for model in ('CV','CA','CT','IMM'):
            a=next(r for r in before if r['model']==model and r['issue_time_s']==.5)
            b=next(r for r in after if r['model']==model and r['issue_time_s']==.5)
            for axis in 'xyz':
                self.assertEqual(a[f'predicted_{axis}_m'],b[f'predicted_{axis}_m'])
            self.assertAlmostEqual(b['error_m'],100.)

    def test_missing_future_bracket_drops_entire_issue_window(self):
        t=np.arange(0.,5.01,.05)
        t=t[(t<1.4)|(t>1.6)]
        p=np.column_stack((10*t,0*t,0*t))
        rows,skipped=evaluate(t,p,[.5,1.])
        self.assertGreater(skipped,0)
        self.assertFalse(any(r['issue_time_s']==.5 for r in rows))

    def test_real_cli_pipeline_exports_finite_statistics_and_figures(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);logs=[]
            t=np.arange(0.,4.01,.05)
            for vehicle in (1,2):
                log=root/f'vehicle{vehicle}';log.mkdir();logs.append(str(log))
                with (log/'positions.csv').open('w',newline='') as stream:
                    writer=csv.writer(stream)
                    writer.writerow(['timestamp_sample_us','est_world_x_m','est_world_y_m','est_world_z_m'])
                    writer.writerows((round(stamp*1e6),10*stamp,vehicle*5,25.) for stamp in t)
            (root/'summary.json').write_text(json.dumps(dict(completed=True,vehicle_logs=logs)))
            output=root/'analysis'
            args=argparse.Namespace(race=root,output=output,horizons=[1.],interval_s=.5,
                                   history_s=.5,max_gap_s=.15,color_max_m=5.,
                                   formats=['png','pdf','svg'],dpi=50)
            summary=run(args)
            self.assertEqual(len(summary['prediction_errors']),8)
            self.assertEqual(len(summary['filtered_prediction_errors']),6)
            self.assertEqual(summary['color_scale']['maximum_m'],5.)
            self.assertTrue(all(r['rmse_m']<1e-10 for r in summary['prediction_errors']))
            for stem in ('lap_error_map_1s','prediction_error_over_time','imm_model_probabilities'):
                for extension in args.formats:
                    self.assertGreater((output/f'{stem}.{extension}').stat().st_size,1000)
            exported=json.loads((output/'prediction_error_summary.json').read_text())
            self.assertEqual(exported['models'],['CV','CA','CT','IMM'])
            with (output/'prediction_error_samples.csv').open() as stream:
                rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),sum(c['accepted_windows'] for c in summary['coverage'])*4)
            imm_rows=[r for r in rows if r['model']=='IMM']
            self.assertTrue(all(float(r['covariance_xx_m2'])>=0 for r in imm_rows))
            with (output/'imm_model_probabilities.csv').open() as stream:
                probabilities=list(csv.DictReader(stream))
            for row in probabilities:
                self.assertAlmostEqual(sum(float(row[f'probability_{m}']) for m in ('CV','CA','CT')),1.)


if __name__=='__main__':unittest.main()
