"""Score issued CV/CA forecasts only when future observations arrive."""
from collections import defaultdict
import numpy as np
from risk_baseline import predict
from airspeeder_core.prediction_evaluation import Matcher, Prediction


class LivePredictionErrors:
    def __init__(self,max_gap=0.15):
        self.matchers={(model,i):Matcher(max_gap_s=max_gap)
                       for model in ('CV','CA') for i in range(2)}
        self.errors=defaultdict(list)
        self.last_issue=None
        self.dropped=0

    def collect(self,model,i,matches,dropped):
        self.dropped+=len(dropped)
        for match in matches:
            horizon=round(match.prediction.offset_ns/1e9,1)
            self.errors[model,i,horizon].append(float(np.linalg.norm(match.error)))

    def observe(self,i,stamp,position):
        for model in ('CV','CA'):
            matches,dropped=self.matchers[model,i].add_state(round(stamp*1e9),tuple(position))
            self.collect(model,i,matches,dropped)

    def issue(self,stamp,states):
        if self.last_issue == stamp:return
        self.last_issue=stamp
        for model in ('CV','CA'):
            for i,state in enumerate(states):
                for horizon,point in zip((.5,1.,1.5,2.),predict(state,[.5,1.,1.5,2.],model)):
                    matches,dropped=self.matchers[model,i].add_prediction(
                        Prediction(round(stamp*1e9),round(horizon*1e9),tuple(point)))
                    self.collect(model,i,matches,dropped)

    def report(self):
        rows=[]
        for (model,i,horizon),values in sorted(self.errors.items()):
            a=np.array(values)
            rows.append(dict(model=model,vehicle=i+1,horizon_s=horizon,count=len(a),
                             rmse_m=float(np.sqrt(np.mean(a*a))),
                             p95_m=float(np.percentile(a,95)),maximum_m=float(a.max())))
        return rows
