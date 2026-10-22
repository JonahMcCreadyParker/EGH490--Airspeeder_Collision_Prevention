"""Own-motion asymmetric pair-displacement boundaries; not aircraft volumes.

Six directional radii retain the base clearance ellipsoid. Forecast course
changes rotate the frame; lateral growth follows own predicted turn excursion.
This is an asymmetric ellipsoid approximation, not an exact swept corridor.
"""
import math
import numpy as np
from risk_baseline import (predict, coordinated_turn_rate, heading_envelope,
                           envelope_metrics, validate_layers)

ENVELOPE_MODELS=('directional','symmetric')


class LateralSmoother:
    """Causal peak/release on excess left/right margins, in the motion frame.

    Expansion is immediate. Release decays exponentially in observation time,
    never wall time. Duplicate paused samples cannot advance the smoother.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.stamp=None;self.key=None;self.excess=None

    def update(self,stamp,raw,key,release_s,max_gap_s):
        raw=np.asarray(raw,dtype=float)
        if (not math.isfinite(release_s) or release_s<0
                or not math.isfinite(max_gap_s) or max_gap_s<=0):
            raise ValueError('Release must be nonnegative and smoothing gap positive.')
        if not math.isfinite(stamp) or raw.shape!=(2,2) or not np.isfinite(raw).all() or np.any(raw<0):
            raise ValueError('Finite timestamp and nonnegative two-vehicle lateral margins required.')
        if self.stamp is None or key!=self.key or stamp<self.stamp or stamp-self.stamp>max_gap_s:
            self.excess=raw.copy()
        else:
            dt=stamp-self.stamp
            retained=self.excess*np.exp(-dt/release_s) if release_s>0 else raw
            self.excess=np.maximum(raw,retained)
        self.stamp=stamp;self.key=key
        return self.excess.copy()


def velocities(state,offsets,model):
    times=np.asarray(offsets)
    result=np.tile(state[1],(len(times),1))
    if model=='CA':result+=times[:,None]*state[2]
    if model=='CT':
        theta=coordinated_turn_rate(state)*times;c=np.cos(theta);s=np.sin(theta)
        result[:,0]=c*state[1][0]-s*state[1][1]
        result[:,1]=s*state[1][0]+c*state[1][1]
    return result


def geometry(state,offsets,model,base,forward_s,rear_s,growth,speed_floor,
             lateral_s=None,lateral_uncertainty_m=(0.,0.)):
    offsets=np.asarray(offsets,dtype=float)
    positions=predict(state,offsets,model)
    velocity=velocities(state,offsets,model)
    speeds=np.linalg.norm(velocity[:,:2],axis=1)
    fallback=speeds<speed_floor
    headings=np.arctan2(velocity[:,1],velocity[:,0]);headings[fallback]=0.
    c=np.cos(headings);s=np.sin(headings)
    # Causal forecasts beyond each evaluation time, never future observations.
    lookahead=np.linspace(0.,forward_s,max(2,int(math.ceil(forward_s/.05))+1))
    future=predict(state,(offsets[:,None]+lookahead).ravel(),model).reshape(len(offsets),-1,3)
    delta=future-positions[:,None,:]
    longitudinal=c[:,None]*delta[:,:,0]+s[:,None]*delta[:,:,1]
    lateral_s=forward_s if lateral_s is None else lateral_s
    side_times=np.linspace(0.,lateral_s,max(2,int(math.ceil(lateral_s/.05))+1))
    side_future=predict(state,(offsets[:,None]+side_times).ravel(),model).reshape(len(offsets),-1,3)
    side_delta=side_future-positions[:,None,:]
    lateral=-s[:,None]*side_delta[:,:,0]+c[:,None]*side_delta[:,:,1]
    front=base[0]+np.maximum(0,longitudinal.max(axis=1))
    rear=base[0]+speeds*rear_s
    left=base[1]+np.maximum(0,lateral.max(axis=1))+lateral_uncertainty_m[0]
    right=base[1]+np.maximum(0,-lateral.min(axis=1))+lateral_uncertainty_m[1]
    up=base[2]+np.maximum(0,delta[:,:,2].max(axis=1))
    down=base[2]+np.maximum(0,-delta[:,:,2].min(axis=1))
    extents=np.column_stack((front,rear,left,right,up,down))
    # With no reliable horizontal course, do not invent forward orientation.
    extents[fallback]=(max(base)+max(lateral_uncertainty_m)+
        np.linalg.norm(velocity[fallback],axis=1)[:,None]*max(forward_s,lateral_s))
    extents+=offsets[:,None]*growth
    return positions,headings,extents,fallback


def directional_envelope(states,offsets,model,pair_axes,forward_s=.5,rear_s=.1,
                         uncertainty_growth_mps=0.,heading_speed_floor=.5,
                         layer_fractions=(.25,.5,1.),lateral_s=None,
                         lateral_uncertainty_m=(0.,0.),lateral_release_s=0.,
                         smoother=None,issue_time_s=None,smoothing_max_gap_s=.5):
    base=np.asarray(pair_axes,dtype=float);offsets=np.asarray(offsets,dtype=float)
    if base.shape!=(3,) or not np.isfinite(base).all() or np.any(base<=0):
        raise ValueError('Three positive finite combined pair margins required.')
    if (not np.isfinite(offsets).all() or len(offsets)<2 or offsets[0]!=0
            or np.any(np.diff(offsets)<=0)):
        raise ValueError('Offsets must increase strictly from zero.')
    if (not all(math.isfinite(x) and x>=0 for x in (forward_s,rear_s,uncertainty_growth_mps))
            or rear_s>forward_s or not math.isfinite(heading_speed_floor) or heading_speed_floor<=0):
        raise ValueError('Require 0 <= rear allowance <= forward allowance, finite growth and positive heading floor.')
    fractions=validate_layers(layer_fractions)
    lateral_s=forward_s if lateral_s is None else lateral_s
    uncertainty=np.asarray(lateral_uncertainty_m,dtype=float)
    if (uncertainty.shape!=(2,) or not np.isfinite(uncertainty).all() or np.any(uncertainty<0)
            or not math.isfinite(lateral_s) or lateral_s<0
            or not math.isfinite(lateral_release_s) or lateral_release_s<0
            or not math.isfinite(smoothing_max_gap_s) or smoothing_max_gap_s<=0):
        raise ValueError('Lateral times/margins must be finite and nonnegative; smoothing gap must be positive.')
    shapes=[geometry(state,offsets,model,base,forward_s,rear_s,
                     uncertainty_growth_mps,heading_speed_floor,lateral_s,uncertainty) for state in states]
    raw_extents=[shape[2].copy() for shape in shapes]
    smoothing_active=smoother is not None and issue_time_s is not None and lateral_release_s>0
    if smoothing_active:
        key=(model,tuple(base),forward_s,rear_s,lateral_s,tuple(uncertainty),
             lateral_release_s,uncertainty_growth_mps,heading_speed_floor)
        raw=np.array([shape[2][0,2:4]-base[1] for shape in shapes])
        retained=smoother.update(issue_time_s,raw,key,lateral_release_s,smoothing_max_gap_s)
        for i,shape in enumerate(shapes):
            if shape[3][0]:
                smoother.excess[i]=raw[i]
                retained[i]=raw[i]
            held=retained[i][None,:]*np.exp(-offsets[:,None]/lateral_release_s)
            active=~shape[3]
            shape[2][active,2:4]=np.maximum(shape[2][active,2:4],
                base[1]+offsets[active,None]*uncertainty_growth_mps+held[active])
    elif smoother is not None:
        smoother.reset()
    results=[]
    for ownship in (0,1):
        positions,headings,extents,fallback=shapes[ownship]
        relative=shapes[1-ownship][0]-positions
        c=np.cos(headings);s=np.sin(headings)
        local=np.column_stack((c*relative[:,0]+s*relative[:,1],
                               -s*relative[:,0]+c*relative[:,1],relative[:,2]))
        selected=np.column_stack((np.where(local[:,0]>=0,extents[:,0],extents[:,1]),
                                  np.where(local[:,1]>=0,extents[:,2],extents[:,3]),
                                  np.where(local[:,2]>=0,extents[:,4],extents[:,5])))
        scaled=local/selected
        metric=envelope_metrics(offsets,scaled,np.ones(len(offsets)))
        raw_selected=np.column_stack((
            np.where(local[:,0]>=0,raw_extents[ownship][:,0],raw_extents[ownship][:,1]),
            np.where(local[:,1]>=0,raw_extents[ownship][:,2],raw_extents[ownship][:,3]),
            np.where(local[:,2]>=0,raw_extents[ownship][:,4],raw_extents[ownship][:,5])))
        raw_metric=envelope_metrics(offsets,local/raw_selected,np.ones(len(offsets)))
        normalized=metric.pop('minimum_clearance_m')
        issue=extents[0]
        axes=np.maximum(issue[::2],issue[1::2])
        result=dict(ownship=ownship+1,shape='directional',
                    heading_rad=float(headings[0]),isotropic_fallback=bool(fallback[0]),
                    issue_extents_m=issue.tolist(),issue_semi_axes_m=axes.tolist(),
                    raw_issue_extents_m=raw_extents[ownship][0].tolist(),
                    raw_first_entry_s=raw_metric['first_entry_s'],
                    lateral_retained_margin_m=(issue[2:4]-raw_extents[ownship][0,2:4]).tolist(),
                    minimum_normalized_clearance=normalized,**metric)
        layers=[];previous=0.;duration=0.
        for index,fraction in enumerate(fractions,1):
            boundary=envelope_metrics(offsets,scaled/fraction,np.ones(len(offsets)))
            clearance=boundary.pop('minimum_clearance_m')
            layers.append(dict(layer=index,inner_fraction=previous,outer_fraction=fraction,
                issue_semi_axes_m=(axes*fraction).tolist(),issue_extents_m=(issue*fraction).tolist(),
                minimum_normalized_clearance=clearance,
                region_duration_s=max(0.,boundary['breach_duration_s']-duration),**boundary))
            previous=fraction;duration=boundary['breach_duration_s']
        result['layers']=layers
        radius=float(np.linalg.norm(scaled[0]))
        result['current_layer']=next((i for i,f in enumerate(fractions,1) if radius<=f),None)
        results.append(result)
    entries=[r['first_entry_s'] for r in results if r['first_entry_s'] is not None]
    raw_entries=[r['raw_first_entry_s'] for r in results if r['raw_first_entry_s'] is not None]
    return dict(model='directional',per_vehicle=results,first_entry_s=min(entries) if entries else None,
        raw_first_entry_s=min(raw_entries) if raw_entries else None,
        lateral_smoothing_active=smoothing_active,lateral_lookahead_s=lateral_s,
        lateral_uncertainty_m=uncertainty.tolist(),lateral_release_s=lateral_release_s,
        minimum_normalized_clearance=min(r['minimum_normalized_clearance'] for r in results),
        combination='breach if either ownship directional pair-displacement boundary is entered')


def selected_envelope(states,offsets,model,settings,smoother=None,issue_time_s=None):
    choice=settings.get('envelope_model','symmetric')
    common=(states,offsets,model,settings['pair_axes_m'])
    if choice=='directional':
        return directional_envelope(*common,settings.get('forward_time_s',.5),
            settings.get('rear_time_s',.1),settings['uncertainty_growth_mps'],
            settings['heading_speed_floor_mps'],settings['layer_fractions'],
            settings.get('lateral_time_s',settings.get('forward_time_s',.5)),
            settings.get('lateral_uncertainty_m',[0.,0.]),settings.get('lateral_release_s',0.),
            smoother,issue_time_s,settings.get('lateral_smoothing_max_gap_s',.5))
    if choice!='symmetric':raise ValueError('Unknown envelope model.')
    if smoother is not None:smoother.reset()
    result=heading_envelope(*common,settings['response_s'],settings['uncertainty_growth_mps'],
                            settings['heading_speed_floor_mps'],settings['layer_fractions'])
    result['model']='symmetric'
    return result
