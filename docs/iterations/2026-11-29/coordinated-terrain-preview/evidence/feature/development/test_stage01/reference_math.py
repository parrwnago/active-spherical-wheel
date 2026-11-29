"""Pure chart/frame/rolling reference math; no physical plant or forecast."""
import numpy as np
from scipy.optimize import lsq_linear


def qmul(a,b):
    w,x,y,z=np.asarray(a);v,i,j,k=np.asarray(b)
    return np.array([w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v])


def qconj(q):return np.asarray(q)*np.array([1.,-1.,-1.,-1.])


def rotation(q):
    w,x,y,z=np.asarray(q)/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def project_disk(value,limit):
    value=np.asarray(value,float);length=float(np.linalg.norm(value))
    return value.copy() if length<=limit else value*(limit/length)


def native_theta(equilibrium_quat,reference_quat):
    relative=qmul(qconj(equilibrium_quat),reference_quat);relative/=np.linalg.norm(relative)
    if relative[0]<0:relative=-relative
    if abs(relative[3])>1e-10:raise ValueError('Native incoming attitude is not an equilibrium-relative tilt chart')
    length=float(np.linalg.norm(relative[1:]))
    return np.zeros(2) if length<1e-12 else 2*np.arctan2(length,relative[0])*relative[1:3]/length


def terrain_theta(normal,lean_factor,lean_gain,max_tilt_rad):
    normal=np.asarray(normal,float)
    if normal.shape!=(3,) or not np.isfinite(normal).all() or np.linalg.norm(normal)<1e-12:
        raise ValueError('Finite unit ideal-map normal required')
    normal=normal/np.linalg.norm(normal)
    lean=-float(lean_gain)*float(lean_factor)*normal[:2]
    limit=np.sin(max_tilt_rad);lean=project_disk(lean,limit);size=float(np.linalg.norm(lean))
    return np.zeros(2) if size<1e-12 else np.arcsin(size)*np.array([-lean[1],lean[0]])/size


def minimal_up_rate(q_tilt,omega_equilibrium,equilibrium_quat,actual_body_rotation):
    up_equilibrium=rotation(q_tilt)[:,2]
    omega=np.asarray(omega_equilibrium,float)
    minimal=omega-up_equilibrium*float(omega@up_equilibrium)
    eq_rotation=rotation(equilibrium_quat)
    world=eq_rotation@minimal;body=np.asarray(actual_body_rotation).T@world
    return dict(desired_up_world=eq_rotation@up_equilibrium,
        omega_equilibrium_raw=omega.copy(),omega_equilibrium_minimal=minimal,
        omega_world=world,omega_body=body,equilibrium_rotation=eq_rotation,
        actual_body_rotation=np.asarray(actual_body_rotation).copy())


def allocate(rows,body_rotation_jacobian,velocity_xy,omega_body,settings):
    rows=np.asarray(rows,float).reshape(-1,2,5);jrot=np.asarray(body_rotation_jacobian,float).reshape(-1,2,3)
    velocity=np.asarray(velocity_xy,float);omega=np.asarray(omega_body,float)
    if len(rows)!=len(jrot) or velocity.shape!=(2,) or omega.shape!=(3,):raise ValueError('Rolling reference shapes differ')
    if not all(np.isfinite(v).all() for v in [rows,jrot,velocity,omega]):raise ValueError('Finite rolling reference inputs required')
    scale=np.asarray(settings['rolling_preference_scale'],float);bounds=np.asarray(settings['drive_reference_bounds'],float)
    matrix=rows.reshape(-1,5);rotation_velocity=np.einsum('kij,j->ki',jrot,omega)
    rhs=(-velocity[None,:]-rotation_velocity).reshape(-1)
    unbounded=scale*np.linalg.lstsq(matrix*scale,rhs,rcond=1e-7)[0] if len(rows) else np.zeros(5)
    fallback=bool(np.any(abs(unbounded)>bounds));success=True;status='native_scaled_least_squares'
    if fallback:
        result=lsq_linear(matrix*scale,rhs,bounds=(-bounds/scale,bounds/scale),method='trf',
            tol=settings['bounded_solver_tolerance'],lsq_solver='exact',max_iter=settings['bounded_solver_max_iterations'])
        success=bool(result.success and np.isfinite(result.x).all())
        drive=scale*result.x if success else np.clip(unbounded,-bounds,bounds)
        status='bounded_scaled_least_squares' if success else 'bounded_solver_failure_clip'
    else:drive=unbounded.copy()
    residual=(matrix@drive-rhs).reshape(-1,2)
    return dict(rows=rows,body_rotation_jacobian=jrot,velocity_xy=velocity.copy(),omega_body=omega.copy(),
        rotation_velocity_xy=rotation_velocity,rhs=rhs,matrix=matrix,preference_scale=scale,bounds=bounds,
        unbounded_drive=unbounded,drive=drive,residual_xy=residual,bounded_fallback=fallback,
        solver_success=success,mode=status,active_bounds=np.isclose(abs(drive),bounds,atol=1e-9,rtol=0))
