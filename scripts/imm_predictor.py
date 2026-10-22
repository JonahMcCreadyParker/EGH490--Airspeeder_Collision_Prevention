"""Standard position-observation CV/CA/CT IMM with EKF measurement updates.

Common augmented state: [px,py,pz,vx,vy,vz,ax,ay,az,omega].
World XY is horizontal; omega is counterclockwise rad/s. CV removes a/omega,
CA removes omega, CT uses vertical CV and centripetal horizontal acceleration.
The common coordinates allow identity conversion during interaction.
"""
from dataclasses import asdict, dataclass
from collections import deque
import numpy as np
from risk_baseline import MODELS, coordinated_turn_rate, state_from_history


@dataclass(frozen=True)
class IMMSettings:
    # Untuned research defaults, not identified sensor/dynamics parameters.
    measurement_std_m: float = .25
    acceleration_psd: float = .5  # White acceleration intensity, m^2/s^3 (CV/CT).
    jerk_psd: float = 2.         # White jerk intensity, m^2/s^5 (CA).
    turn_acceleration_psd: float = .02  # Turn-rate random walk, rad^2/s^3 (CT).
    switch_rate_per_s: float = .2  # Total exit rate; mean mode residence 5 s.
    initial_velocity_std_mps: float = 2.
    initial_acceleration_std_mps2: float = 2.
    initial_turn_std_rad_s: float = .3
    forecast_step_s: float = .05  # Predict-only IMM rollout discretisation.

    def __post_init__(self):
        values=asdict(self)
        if any(not np.isfinite(v) or v<=0 for v in values.values()):
            raise ValueError('IMM settings must be finite and positive.')


def transition_matrix(dt,settings):
    """Exact symmetric continuous-time Markov transition, rows source→target."""
    if not np.isfinite(dt) or dt<0:raise ValueError('Nonnegative finite dt required.')
    uniform=np.ones((3,3))/3
    return uniform+(np.eye(3)-uniform)*np.exp(-1.5*settings.switch_rate_per_s*dt)


def motion(x,dt,model):
    """Deterministic mean and analytic EKF transition Jacobian."""
    if model not in MODELS:raise ValueError('Expected CV, CA or CT.')
    out=np.zeros(10);f=np.zeros((10,10))
    out[:3]=x[:3]+dt*x[3:6];out[3:6]=x[3:6]
    f[:3,:3]=np.eye(3);f[:3,3:6]=dt*np.eye(3);f[3:6,3:6]=np.eye(3)
    if model=='CA':
        out[:3]+=.5*dt*dt*x[6:9];out[3:6]+=dt*x[6:9];out[6:9]=x[6:9]
        f[:3,6:9]=.5*dt*dt*np.eye(3);f[3:6,6:9]=dt*np.eye(3);f[6:9,6:9]=np.eye(3)
    if model=='CT':
        w=x[9];theta=w*dt;c=np.cos(theta);s=np.sin(theta)
        a=dt*np.sinc(theta/np.pi);b=.5*w*dt*dt*np.sinc(theta/(2*np.pi))**2
        if abs(theta)<1e-3:
            da=dt*dt*(-theta/3+theta**3/30-theta**5/840)
            db=dt*dt*(.5-theta**2/8+theta**4/144-theta**6/5760)
        else:
            da=(theta*c-s)/(w*w)
            db=(theta*s-2*np.sin(theta/2)**2)/(w*w)
        vx,vy=x[3:5]
        out[:2]=x[:2]+np.array([a*vx-b*vy,b*vx+a*vy])
        rotation=np.array([[c,-s],[s,c]])
        out[3:5]=rotation@x[3:5];out[9]=w
        out[6:8]=w*np.array([-out[4],out[3]])
        f[:2,3:5]=[[a,-b],[b,a]]
        f[:2,9]=[da*vx-db*vy,db*vx+da*vy]
        f[3:5,3:5]=rotation
        f[3:5,9]=dt*np.array([-out[4],out[3]])
        f[9,9]=1.
        f[6,:]=-w*f[4,:];f[6,9]-=out[4]
        f[7,:]=w*f[3,:];f[7,9]+=out[3]
    return out,f


def process_noise(dt,model,settings):
    q=np.eye(10)*1e-12*dt
    for axis in range(3):
        if model=='CA':
            block=settings.jerk_psd*np.array([
                [dt**5/20,dt**4/8,dt**3/6],
                [dt**4/8,dt**3/3,dt**2/2],[dt**3/6,dt**2/2,dt]])
            indices=[axis,axis+3,axis+6]
        else:
            block=settings.acceleration_psd*np.array([[dt**3/3,dt**2/2],[dt**2/2,dt]])
            indices=[axis,axis+3]
        q[np.ix_(indices,indices)]+=block
    if model=='CT':q[9,9]+=settings.turn_acceleration_psd*dt
    return q


def propagate(x,p,dt,model,settings):
    mean,f=motion(x,dt,model)
    covariance=f@p@f.T+process_noise(dt,model,settings)
    return mean,(covariance+covariance.T)/2


def correct(x,p,z,settings):
    """Gaussian innovation likelihood and Joseph-stabilised covariance."""
    r=np.eye(3)*settings.measurement_std_m**2
    residual=z-x[:3];s=p[:3,:3]+r
    chol=np.linalg.cholesky(s)
    whitened=np.linalg.solve(chol,residual)
    log_likelihood=-.5*(3*np.log(2*np.pi)+2*np.log(np.diag(chol)).sum()+whitened@whitened)
    gain=np.linalg.solve(s,p[:3,:]).T
    mean=x+gain@residual
    update=np.eye(10);update[:,:3]-=gain
    covariance=update@p@update.T+gain@r@gain.T
    return mean,(covariance+covariance.T)/2,float(log_likelihood)


def combine(means,covariances,weights):
    mean=np.einsum('i,ij->j',weights,means)
    delta=means-mean
    covariance=np.einsum('i,ijk->jk',weights,covariances)+np.einsum('i,ij,ik->jk',weights,delta,delta)
    return mean,(covariance+covariance.T)/2


def interact_predict(means,covariances,weights,dt,settings):
    priors=weights@transition_matrix(dt,settings)
    mixing=weights[:,None]*transition_matrix(dt,settings)/priors[None,:]
    branches=[]
    for j,model in enumerate(MODELS):
        mean,covariance=combine(means,covariances,mixing[:,j])
        branches.append(propagate(mean,covariance,dt,model,settings))
    return np.array([b[0] for b in branches]),np.array([b[1] for b in branches]),priors


class IMM:
    def __init__(self,state,stamp,settings=None):
        self.settings=settings or IMMSettings()
        x=np.r_[state[0],state[1],state[2],coordinated_turn_rate(state)]
        if x.shape!=(10,) or not np.isfinite(x).all() or not np.isfinite(stamp):
            raise ValueError('Finite initial state and timestamp required.')
        s=self.settings
        p=np.diag([s.measurement_std_m**2]*3+[s.initial_velocity_std_mps**2]*3+
                  [s.initial_acceleration_std_mps2**2]*3+[s.initial_turn_std_rad_s**2])
        self.means=np.array([motion(x,0.,model)[0] for model in MODELS])
        self.covariances=np.array([p.copy() for _ in MODELS])
        self.weights=np.full(3,1/3);self.stamp=float(stamp)
        # Separate single-model controls: same observations, initialisation and noise.
        self.single_means=self.means.copy();self.single_covariances=self.covariances.copy()

    def observe(self,stamp,position):
        dt=stamp-self.stamp
        z=np.asarray(position,dtype=float)
        if not np.isfinite(dt) or dt<=0 or z.shape!=(3,) or not np.isfinite(z).all():
            raise ValueError('Observations must be finite and strictly ordered.')
        predicted_means,predicted_covariances,priors=interact_predict(
            self.means,self.covariances,self.weights,dt,self.settings)
        updated_means=[];updated_covariances=[];likelihoods=[]
        for j,model in enumerate(MODELS):
            mean,covariance=predicted_means[j],predicted_covariances[j]
            mean,covariance,likelihood=correct(mean,covariance,z,self.settings)
            updated_means.append(mean);updated_covariances.append(covariance);likelihoods.append(likelihood)
            sm,sp=propagate(self.single_means[j],self.single_covariances[j],dt,model,self.settings)
            self.single_means[j],self.single_covariances[j],_=correct(sm,sp,z,self.settings)
        log_weights=np.log(np.maximum(priors,1e-300))+likelihoods
        log_weights-=max(log_weights)
        weights=np.exp(log_weights);weights/=weights.sum()
        self.means=np.array(updated_means);self.covariances=np.array(updated_covariances)
        self.weights=weights;self.stamp=float(stamp)

    def forecast(self,offsets):
        """Non-mutating predict-only IMM rollout with between-mode covariance.

        Markov transitions and state interaction continue on forecast substeps;
        no hypothetical measurements or future likelihoods are introduced.
        """
        offsets=np.asarray(offsets,dtype=float)
        if offsets.ndim!=1 or not np.isfinite(offsets).all() or np.any(offsets<0):
            raise ValueError('Finite nonnegative forecast offsets required.')
        order=np.argsort(offsets)
        means=np.empty((len(offsets),3));covariances=np.empty((len(offsets),3,3))
        single={m:np.empty((len(offsets),3)) for m in MODELS}
        xs=self.means.copy();ps=self.covariances.copy();weights=self.weights.copy()
        elapsed=0.
        for index in order:
            dt=float(offsets[index])
            while elapsed<dt-1e-12:
                step=min(self.settings.forecast_step_s,dt-elapsed)
                xs,ps,weights=interact_predict(xs,ps,weights,step,self.settings)
                elapsed+=step
            mean,covariance=combine(xs,ps,weights)
            means[index]=mean[:3];covariances[index]=covariance[:3,:3]
            for j,model in enumerate(MODELS):
                single[model][index]=motion(self.single_means[j],dt,model)[0][:3]
        return means,covariances,single


class RecordedIMM:
    """Advance once through observed samples; reset after gaps/backward seeks."""
    def __init__(self,times,positions,history=.5,max_gap=.15,settings=None):
        self.times=times;self.positions=positions;self.history=history;self.max_gap=max_gap
        self.settings=settings or IMMSettings()
        self.index=0;self.filter=None;self.last_request=None;self.resets=0
        self.recent=deque()

    def advance(self,stamp):
        if self.last_request is not None and stamp<self.last_request:
            self.index=0;self.filter=None;self.recent.clear();self.resets+=1
        self.last_request=stamp
        end=int(np.searchsorted(self.times,stamp,side='right'))
        for index in range(self.index,end):
            time=float(self.times[index]);position=self.positions[index]
            if self.recent and time-self.recent[-1][0]>self.max_gap:
                self.recent.clear();self.filter=None;self.resets+=1
            self.recent.append((time,position))
            while self.recent and self.recent[0][0]<time-self.history:
                self.recent.popleft()
            if self.filter is None:
                state=state_from_history(np.array([r[0] for r in self.recent]),
                    np.array([r[1] for r in self.recent]),time,self.history,self.max_gap)
                if state is not None:self.filter=IMM(state,time,self.settings)
            else:self.filter.observe(time,position)
        self.index=end
        if self.filter is None or stamp-self.filter.stamp>self.max_gap:return None
        return self.filter
