"""Independent exact nativePolyline stop-and-turn reference arithmetic."""
import numpy as np

class Reference:
    """Closed-form per-leg cruise; zero velocity/acceleration at every corner."""
    def __init__(self,spec):
        self.spec=spec
        self.points=np.asarray(spec['waypoints'],float)
        edge=np.diff(self.points,axis=0)
        self.lengths=np.sqrt(np.sum(edge*edge,axis=1))
        self.speed=float(spec['speed_m_s']);self.start=float(spec['start_s']);self.ramp=float(spec['ramp_s'])
        if np.any(self.lengths<=self.speed*self.ramp):raise ValueError('Each nativePolyline leg must exceed one ramp distance')
        self.units=edge/self.lengths[:,None]
        self.leg_duration=self.lengths/self.speed+self.ramp
        self.leg_starts=np.r_[0.,np.cumsum(self.leg_duration)[:-1]]
        self.arc_starts=np.r_[0.,np.cumsum(self.lengths)[:-1]]
        self.length=float(self.lengths.sum());self.duration=float(self.leg_duration.sum())
        if abs(self.length-float(spec['length_m']))>1e-9 or abs(self.duration-float(spec['duration_s']))>1e-8:
            raise AssertionError('Independent polyline length/time disagree with declared native route')
    def at(self,times):
        t=np.asarray(times,float)
        elapsed=np.clip(t-self.start,0.,self.duration)
        index=np.clip(np.searchsorted(self.leg_starts,elapsed,side='right')-1,0,len(self.lengths)-1)
        local=np.clip(elapsed-self.leg_starts[index],0.,self.leg_duration[index])
        length,total=self.lengths[index],self.leg_duration[index]
        speed=length/(total-self.ramp)
        low,high=local<self.ramp,local>total-self.ramp
        r=np.where(high,(total-local)/self.ramp,local/self.ramp)
        polynomial=r**3-.5*r**4
        s=np.where(low,speed*self.ramp*polynomial,np.where(high,length-speed*self.ramp*polynomial,speed*(local-self.ramp/2)))
        velocity=np.where(low|high,speed*r*r*(3.-2.*r),speed)
        acceleration=np.where(low,6*speed*r*(1.-r)/self.ramp,np.where(high,-6*speed*r*(1.-r)/self.ramp,0.))
        tangent=self.units[index]
        return dict(reference_xy=self.points[index]+s[:,None]*tangent,
                    reference_velocity_m_s=velocity[:,None]*tangent,
                    reference_acceleration_m_s2=acceleration[:,None]*tangent,
                    reference_tangent=tangent,reference_phase_u=(self.arc_starts[index]+s)/self.length,
                    normalized_motion_clock=np.clip((t-self.start)/self.duration,0,1))
