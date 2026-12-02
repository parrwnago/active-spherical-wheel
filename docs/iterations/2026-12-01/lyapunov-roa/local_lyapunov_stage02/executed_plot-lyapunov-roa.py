#!/usr/bin/env python3
"""I-118: visualize saved LQR Lyapunov matrices; no new physics or linearization."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
SCALES = np.array([.15, .15, .005, .15, .15, .5, 1., 1., 1., 1., 1., .1, 1., 1., 1., 10., 10., 10.])
Q_DIAG = np.array([2., 2., 1., 30., 30., .01, .001, .001, .001, 2., 2., .1, 4., 4., .05, .01, .01, .01])
R_DIAG = np.array([.3, .3, .3, 1., 1.])


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def bind(path):
    path = Path(path).resolve()
    return dict(path=str(path.relative_to(ROOT)), bytes=path.stat().st_size, sha256=sha(path))


def dump(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False,
                              default=lambda x: x.tolist() if isinstance(x, np.ndarray) else x.item()) + '\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--analysis', type=Path, default=ROOT/'docs/iterations/2026-12-01/poster-control-analysis/controller')
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    base, out = args.analysis.resolve(), args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    source = out/'executed_plot-lyapunov-roa.py'
    shutil.copyfile(__file__, source)
    inputs = [base/name for name in ('linear_models.npz', 'report.json', 'historical_control_schedule.npz',
                                     'historical_cache_metadata.json', 'source/src/spherical_wheel/control.py')]
    dump(out/'registered_before_analysis.json', dict(iteration='I-118', source=bind(source),
         inputs=[bind(p) for p in inputs], new_physics_episodes=0,
         procedure='Algebra on saved I-116 matrices; four deterministic full reduced-linear recurrences; no finite differences or Gazebo.'))
    prior = json.loads((base/'report.json').read_text())
    metadata = json.loads((base/'historical_cache_metadata.json').read_text())
    index = 34
    row = prior['points'][index]
    assert row['index'] == index and row['support'] == 'belt_A'
    assert abs(row['phase_rad']-np.pi/2) < 1e-12
    with np.load(base/'linear_models.npz', allow_pickle=False) as data:
        P, T, Ac, Bc, Kc = [data[f'point_{index:02d}_{name}'].copy() for name in ('P', 'T', 'Ac', 'Bc', 'Kc')]
    with np.load(base/'historical_control_schedule.npz', allow_pickle=False) as cache:
        equilibrium_u = cache['equilibrium_u'][index].copy()
    bounds = np.array(metadata['provenance']['input_bounds'], float)
    assert np.array_equal(bounds, [1.5, .6, .6, .3, .3])
    Qc = T.T @ (Q_DIAG[:, None]*T)
    F = Ac-Bc@Kc
    L = Qc+Kc.T@(R_DIAG[:, None]*Kc)
    identity = F.T@P@F-P+L
    assert np.linalg.eigvalsh(P).min() > 0 and np.linalg.eigvalsh(L).min() > 0
    assert np.linalg.norm(identity)/np.linalg.norm(P) < 1e-10

    # Embed one degree and one degree/s in the 18D physical tangent-error vector.
    # Both directions are actually reachable at this selected belt-A model.
    E = np.zeros((18, 2)); E[3, 0] = np.pi/180; E[12, 1] = np.pi/180
    scaled_E = E/SCALES[:, None]
    W = T.T@scaled_E
    containment = np.linalg.norm(T@W-scaled_E, axis=0)/np.linalg.norm(scaled_E, axis=0)
    assert containment.max() < 1e-10
    H = W.T@P@W
    H = (H+H.T)/2
    margins = 1-abs(equilibrium_u)/bounds
    assert margins.min() > 0
    den = np.einsum('ij,ji->i', Kc, np.linalg.solve(P, Kc.T))
    levels = np.divide(margins**2, den, out=np.full(5, np.inf), where=den > 1e-20)
    rho = float(levels.min())
    assert abs(rho-row['input_admissible_lyapunov_level']) < 1e-12
    assert np.linalg.eigvalsh(H).min() > 0

    # Four declared direction/energy choices. The first is on V=rho; the
    # others start strictly inside. Evolving states are full 13D states.
    directions = np.array([[1., 0.], [0., 1.], [1/np.sqrt(H[0,0]), 1/np.sqrt(H[1,1])],
                           [1/np.sqrt(H[0,0]), -1/np.sqrt(H[1,1])]])
    fractions = np.array([1., .75, .5, .25])
    initial_w = np.array([d*np.sqrt(a*rho/(d@H@d)) for d, a in zip(directions, fractions)])
    dt, steps = .005, 2000
    time = np.arange(steps+1)*dt
    zs = np.empty((4, steps+1, len(P)))
    zs[:, 0] = initial_w@W.T
    for k in range(steps):
        zs[:, k+1] = zs[:, k]@F.T
    values = np.einsum('bni,ij,bnj->bn', zs, P, zs)
    deviations = -zs@Kc.T
    normalized_input = deviations+equilibrium_u/bounds
    costs = np.einsum('bni,ij,bnj->bn', zs[:, :-1], Qc, zs[:, :-1])+np.sum(
        deviations[:, :-1]**2*R_DIAG, axis=2)
    step_residual = np.diff(values, axis=1)+costs
    telescope_residual = costs.sum(axis=1)+values[:, -1]-values[:, 0]
    assert np.diff(values, axis=1).max() < 1e-12
    assert abs(normalized_input).max() <= 1+1e-10
    assert abs(step_residual).max() < 1e-10
    assert abs(telescope_residual).max() < 1e-9
    eig, vec = np.linalg.eigh(H)
    angles = np.linspace(0, 2*np.pi, 721)
    boundary = (vec@(np.sqrt(rho/eig)[:, None]*np.array([np.cos(angles), np.sin(angles)]))).T
    np.savez_compressed(out/'numeric_evidence.npz', P=P, T=T, scales=SCALES, Qc=Qc,
        R=np.diag(R_DIAG), F=F, Kc=Kc, E_degrees=E, W=W, H_degrees=H, rho=rho,
        time_s=time, reduced_state=zs, V=values, stage_cost=costs,
        normalized_total_input=normalized_input, initial_roll_and_rate=initial_w, section_boundary=boundary)
    with (out/'section_boundary.csv').open('w') as file:
        writer=csv.writer(file); writer.writerow(['initial_roll_deg','initial_roll_rate_deg_s'])
        writer.writerows(boundary)
    result = dict(iteration='I-118', status='analyzed', selected_design_index=index,
        support='belt_A', shaft_phase_rad=row['phase_rad'], reduced_dimension=len(P),
        physical_error_indices=dict(roll=3,roll_rate=12),
        equations=dict(coordinates='x=S T z; v=D^(-1)(u-u_star); z_next=Ac z+Bc v',
            stage_cost='z.T Qc z + v.T R v', cost='J=sum_{k=0}^infinity stage_cost[k]',
            lyapunov='V=z.T P z = optimal remaining local-linear LQR cost',
            decrement='V(Fz)-V(z)=-z.T (Qc+Kc.T R Kc) z',
            section='w=[roll_deg,roll_rate_deg_s]; x=E_degrees w; z=Ww; V=w.T H_degrees w',
            input_set='z.T P z <= rho; rho=min_j (1-|u_star_j|/D_j)^2/(Kc_j P^(-1) Kc_j.T)'),
        H_degrees=H, section_polynomial_coefficients=[H[0,0],2*H[0,1],H[1,1]],
        rho=rho, limiting_input=int(np.argmin(levels)), limiting_input_name=row['limiting_input'],
        original_design_bounds=bounds, equilibrium_input=equilibrium_u,
        state_scales=SCALES, Q_diagonal=Q_DIAG, R_diagonal=R_DIAG,
        positive_P_min_eigenvalue=float(np.linalg.eigvalsh(P).min()),
        positive_decrement_matrix_min_eigenvalue=float(np.linalg.eigvalsh(L).min()),
        identity_relative_residual=float(np.linalg.norm(identity)/np.linalg.norm(P)),
        spectral_radius=float(max(abs(np.linalg.eigvals(F)))),
        section_direction_relative_outside_reachable=containment,
        zero_rate_roll_intercept_deg=float(np.sqrt(rho/H[0,0])),
        zero_roll_rate_intercept_deg_s=float(np.sqrt(rho/H[1,1])),
        recurrence=dict(time_step_s=dt,duration_s=float(time[-1]),histories=4,
            initial_points_degrees=initial_w, initial_V_fraction=fractions,
            maximum_V_increment=float(np.diff(values,axis=1).max()),
            maximum_absolute_step_identity_error=float(abs(step_residual).max()),
            maximum_absolute_cost_telescope_error=float(abs(telescope_residual).max()),
            maximum_normalized_total_input=float(abs(normalized_input).max()),
            terminal_V_fraction=values[:,-1]/rho),
        qualifications=['Fixed homogeneous reduced local MuJoCo design model; no nonlinear remainder bound.',
            'The pictured two-dimensional section fixes other physical tangent errors to zero initially; subsequent full 13D trajectories need not stay in that plane.',
            'V is positive definite on the reachable coordinates. Its full-state lift is semidefinite and does not prove every full-state error returns to zero.',
            'Original 0.3m/s belt design bounds differ from 0.6m/s live operating limits.',
            'The complete Gazebo controller changes/blends gains and includes observers, preview and other terms; this is not its certified nonlinear ROA.',
            'The shown ellipse is a conservative input-admissible sublevel set, not a maximum recoverable lean or speed.'],
        new_physics_episodes=0, new_linearizations=0,
        source=bind(source), inputs=[bind(p) for p in inputs])
    dump(out/'report.json', result)

    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                         'axes.spines.right':False,'svg.fonttype':'none','pdf.fonttype':42})
    fig, axes=plt.subplots(1,2,figsize=(10.3,5.8))
    fig.subplots_adjust(left=.08,right=.98,bottom=.32,top=.73,wspace=.31)
    fig.suptitle('A Lyapunov function for one local LQR model',fontsize=16,y=.98)
    fig.text(.5,.91,r'$V(z)=z^\mathsf{T}Pz\qquad V(z_{k+1})-V(z_k)=-z_k^\mathsf{T}(Q_c+K_c^\mathsf{T}RK_c)z_k<0\quad(z_k\ne0)$',
             ha='center',fontsize=12)
    fig.text(.5,.847,'Belt A, shaft π/2  •  fixed flat MuJoCo design model  •  5 ms controller',ha='center',fontsize=10)
    maxx,maxy=np.max(abs(boundary),axis=0)*1.35
    x,y=np.linspace(-maxx,maxx,251),np.linspace(-maxy,maxy,251)
    xx,yy=np.meshgrid(x,y)
    score=(H[0,0]*xx**2+2*H[0,1]*xx*yy+H[1,1]*yy**2)/rho
    axes[0].contourf(xx,yy,score,levels=[0,.25,.5,.75,1],colors=['#edf7f6','#d2ecea','#acdbd8','#82c4c4'])
    contours=axes[0].contour(xx,yy,score,levels=[.25,.5,1,1.5,2],colors='#587d83',linewidths=.7)
    axes[0].clabel(contours,inline=True,fontsize=8,fmt=lambda value:f'{value:g}')
    axes[0].plot(*boundary.T,color='#096b79',lw=2)
    axes[0].set(xlabel='Initial roll error (deg)',ylabel='Initial roll-rate error (deg/s)',
                title='Equal-score contours: V / ρ',xlim=(-maxx,maxx),ylim=(-maxy,maxy))
    axes[0].grid(alpha=.13)
    colors=['#b04435','#355e9a','#7a4a95','#b27819']
    labels=['A','B','C','D']
    for k,(point,color,label) in enumerate(zip(initial_w,colors,labels)):
        axes[0].plot(*point,'o',color=color,ms=5)
        axes[0].annotate(label,point,xytext=(5,5),textcoords='offset points',color=color,fontsize=10,fontweight='bold')
        axes[1].semilogy(time,values[k]/rho,color=color,label=label,lw=1.6)
    axes[1].set(xlabel='Time in the reduced linear model (s)',ylabel='Full reduced-state score V / ρ',
                title='The score decreases along each trajectory',xlim=(0,10),ylim=(1e-11,1.5))
    axes[1].grid(alpha=.17,which='major')
    axes[1].legend(title='Initial point',ncol=4,loc='upper right',fontsize=9,title_fontsize=9)
    fig.text(.276,.16,'Shaded ellipse: input-admissible local linear set (section).\nOther physical errors are zero at the initial point.',ha='center',fontsize=9)
    fig.text(.76,.16,'Each curve evolves all 13 reduced coordinates.\nThese are algebraic trajectories, not new Gazebo trials.',ha='center',fontsize=9)
    fig.text(.5,.075,'Original design limits: 1.5 / 0.6 / 0.6 N m and 0.3 / 0.3 m/s.\nThis local-model ellipse does not certify the complete nonlinear controller’s region of attraction.',
             ha='center',fontsize=9,color='#394951')
    for suffix in ('pdf','svg','png'):
        fig.savefig(out/f'lyapunov_function.{suffix}',dpi=220)
    plt.close(fig)
    dump(out/'artifact_manifest.json',dict(iteration='I-118',files=[bind(p) for p in sorted(out.iterdir()) if p.is_file()]))
    print(json.dumps({key:result[key] for key in ('rho','H_degrees','identity_relative_residual','recurrence')},
                     indent=2,default=lambda x:x.tolist() if isinstance(x,np.ndarray) else x.item()))


if __name__=='__main__':
    main()
