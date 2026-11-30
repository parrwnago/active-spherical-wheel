"""I114 three-page poster-tour method, tracking and honest completion results."""
from pathlib import Path
import argparse,json,sys,textwrap
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'evaluation'))
sys.path.insert(0,str(HERE))
import common as io
from layout import MapCanvas
REG=HERE/'findings_registered_stage01/registration.json'

def register():
    io.snapshot(REG,io.registered_sources(),'Fixedthreepage onecase report: fullnative47m map/planned+actualroute, geometry/profile/method, fullrecord tracking andfixedplannedgoalwindow, all12criteria andactualspatialsectioncoverage. Original12mprototype supersededunrun; no outcome-based result selection, shortened finalwindow, improvement or loadedfeature-contact claim.',inputs=io.consumer_inputs())

def fmt(value,scale=1):return 'not recorded' if value is None else f'{value*scale:.3g}'

def run(a):
    io.verify(REG)
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False)
    report=a.report.resolve();comparison=a.comparison.resolve()
    d=json.loads((io.BASE/'evaluation/definitions.json').read_text())
    static=io.BASE/d['static_validation_relative']
    profile_path=static/d['static_profile_file']
    paths=[report,report.with_name('signals.npz'),report.with_name('sections.json'),comparison,static/'report.json',profile_path,static/'sections.json']
    io.save(out/'registered_before_reports.json',dict(iteration='I-114',registration=io.bind(REG),inputs={str(path.relative_to(io.ROOT)):io.bind(path) for path in paths},scope='Closedofficial reports only; PDFsourcePNGs are not actualPDF rasterization.'))
    r=json.loads(report.read_text());v=json.loads(comparison.read_text());assert v['all_agree'] and v['independent_integrity_pass']
    s=io.arrays(report.with_name('signals.npz'));sections=json.loads(report.with_name('sections.json').read_text());geometry=json.loads((static/'report.json').read_text());profile=io.arrays(profile_path)
    from spherical_wheel.gazebo.mars import MarsYard
    yard=MarsYard();map_canvas=MapCanvas(yard,s['path_xy'],size=900)
    plt.rcParams.update({'font.size':9,'pdf.fonttype':42})
    pdf=out/'I114-long-Mars-demonstration.pdf'
    def maximum(window,key,scale=1):
        row=r['windows'][window][key]
        return None if row is None else row['maximum']*scale
    def emit(writer,figure,index):
        writer.savefig(figure);figure.savefig(out/f'page_{index}.png',dpi=160);plt.close(figure)
    with PdfPages(pdf) as writer:
        fig=plt.figure(figsize=(11.69,8.27));fig.text(.04,.95,'I-114: native baseline on a long scenic Mars route',fontsize=17,weight='bold')
        ax=fig.add_axes([.05,.17,.53,.71]);ax.imshow(map_canvas.base,extent=[-yard.size/2,yard.size/2,-yard.size/2,yard.size/2],origin='upper')
        ax.plot(s['path_xy'][:,0],s['path_xy'][:,1],color='#ffaf3c',lw=1.5,label='Full planned route')
        ax.plot(s['xy'][:,0],s['xy'][:,1],color='#19dcef',lw=1.1,label='All recorded robot positions')
        ax.scatter(*s['path_xy'][0],marker='o',color='#40d889',s=20,label='Planned start')
        ax.scatter(*s['path_xy'][-1],marker='*',color='#f36b9b',s=50,label='Planned goal')
        ax.set(xlabel='World X (m)',ylabel='World Y (m)',title='Native47m DEM elevation and original feature XY projections',aspect='equal')
        ax.legend(loc='upper center',bbox_to_anchor=(.5,-.10),ncol=2,fontsize=8,frameon=False)
        info=[f'Planned route length: {d["route_spec"]["length_m"]:.2f}m; cruise {d["route_spec"]["speed_m_s"]:.3f}m/s',
              f'Planned end: {d["end_s"]:.3f}s, includes ≥10s goal hold',f'Recorded end: {r["end_s"]:.3f}s; {r["rows"]:,} control states',
              f'Physical completion: {r["complete_no_physical_failure"]}',f'All12 application criteria: {r["performance_passed"]}',
              'Native LQR + momentum observer + inferred-contact feedforward',
              'Existing120ms current-plane geometric drive preparation',
              'No camera/map feedback, new controller or heading helper',
              f'{len(d["route_spec"]["waypoints"])-2} planned zero-v/a interior corner stops; continuous recording',
              'Shaft phase−1rad; initial yaw follows first leg; then free',
              '.6m/s live belt caps, unchanged .3m/s design templates/gains',
              'Gazebo Harmonic/DART plant; exact simulated body/encoder state',
              'MuJoCo is controller mirror and display, not plant physics']
        fig.text(.63,.85,'\n'.join(info),va='top',fontsize=9.2,linespacing=1.6)
        ax=fig.add_axes([.65,.24,.30,.21]);ax.plot(profile['distance_m'],profile[d['static_profile_height_key']],color='#a87342');ax.set(xlabel='Planned arc distance (m)',ylabel='DEM elevation (m)',title='Static planned terrain profile');ax.grid(alpha=.2)
        fig.text(.63,.16,'Geometry is selected before outcomes. Native features are present\nas collision geometry; planned proximity does not prove actual\nloaded-feature contact or continuous traversal. Stress screens\nand original application acceptance remain separate.',va='top',fontsize=8.5,linespacing=1.5)
        emit(writer,fig,1)
        fig,axes=plt.subplots(3,2,figsize=(11.69,8.27));t=s['time_s'];stop=d['moving_end_s'];end=d['end_s']
        for ax,key,scale,label in [(axes[0,0],'timed_error_m',1000,'Timed XY error (mm)'),(axes[1,0],'geometric_error_m',1000,'Nearest route distance (mm)'),(axes[2,0],'native_up_error_deg',1,'Body to native target (deg)')]:
            ax.plot(t,s[key]*scale);ax.set(xlabel='Physical time (s)',ylabel=label,xlim=(0,end));ax.axvline(stop,color='gray',ls=':')
        for ax,key,scale,label,limit in [(axes[0,1],'goal_distance_m',1000,'Goal distance (mm)',20),(axes[1,1],'xy_speed_m_s',1000,'XY speed (mm/s)',20),(axes[2,1],'total_angular_speed_rad_s',180/np.pi,'Full angular speed (deg/s)',.05*180/np.pi)]:
            mask=t>=stop-1e-8;ax.plot(t[mask]-stop,s[key][mask]*scale);ax.axhline(limit,color='black',ls=':',label='Final2s limit');ax.set(xlabel='Time after planned stop (s)',ylabel=label,xlim=(0,end-stop));ax.axvspan(end-stop-2,end-stop,color='gray',alpha=.1)
            if not mask.any():ax.text(.5,.5,'Planned goal hold not recorded',transform=ax.transAxes,ha='center')
            ax.legend(fontsize=7)
        for ax in axes.flat:ax.grid(alpha=.2)
        fig.suptitle('All recorded tracking; fixed planned goal windows remain censored after early termination',fontsize=14,weight='bold')
        fig.text(.04,.02,'No last-observed2s substitution. Timed lag, nearest route distance and phase-local cross/along are distinct. Full angular norm, not yaw alone, determines settling.',fontsize=8.5)
        fig.tight_layout(rect=(.01,.06,.99,.94));emit(writer,fig,2)
        fig=plt.figure(figsize=(11.69,8.27));fig.text(.04,.95,'All twelve unchanged criteria and separately observed spatial sections',fontsize=16,weight='bold')
        rows=[]
        for check in r['performance_checks']:
            value=check['actual'];limit=check['limit']
            value=str(value) if isinstance(value,bool) or value is None else f'{value:.4g}'
            limit=str(limit) if isinstance(limit,bool) else f'{limit:.4g}'
            rows.append(['\n'.join(textwrap.wrap(check['name'].replace('_',' '),31)),value,limit,'PASS' if check['passed'] else 'FAIL'])
        ax=fig.add_axes([.025,.28,.57,.58]);ax.axis('off');table=ax.table(cellText=rows,colLabels=['Criterion (SI units)','Actual','Limit','Result'],cellLoc='center',loc='center',colWidths=[.57,.16,.15,.12]);table.auto_set_font_size(False);table.set_fontsize(8.1);table.scale(1,2.05)
        observed=[]
        for row in sections['sections']:
            observed.append(['\n'.join(textwrap.wrap(row['label'],25)),f'{100*row["observed_five_cm_fraction"]:.1f}%',str(row['recorded_near_section_end'])])
        ax=fig.add_axes([.62,.35,.35,.49]);ax.axis('off');table=ax.table(cellText=observed,colLabels=['Planned section','5cm bins\nobserved','Near end\nrecorded'],cellLoc='center',loc='center',colWidths=[.58,.21,.21]);table.auto_set_font_size(False);table.set_fontsize(7.7);table.scale(1,2.)
        fig.text(.63,.28,'Spatial coverage: recordedXY within15cm of the\nreference polyline, nearest arc projected into5cm\nbins. This is descriptive sampled corridor coverage,\nnot proof of uninterrupted travel or loaded rocks.',va='top',fontsize=8.5,linespacing=1.6)
        goal=maximum('final','goal_distance_m',1000);xy=maximum('final','xy_speed_m_s',1000);angular=maximum('final','total_angular_speed_rad_s',180/np.pi)
        text=[f'Final2s goal / XYspeed / full angular maxima: {fmt(goal)}mm / {fmt(xy)}mm/s / {fmt(angular)}deg/s.',
              'Final2s require goal≤20mm, XYspeed≤20mm/s, target-up≤2°, absolute tilt≤15°, full angular≤.05rad/s (2.865°/s).',
              'Completion is separate from acceptance. Every failure remains visible. One start/route does not establish general robustness.',
              'Related tools: Gazebo Harmonic/DART; MuJoCo; Leo Rover/Fictionlab MIT MarsYard2021 assets. Codex/AI assisted orchestration, analysis and writing.']
        fig.text(.04,.15,'\n'.join(text),va='top',fontsize=8.8,linespacing=1.7);emit(writer,fig,3)
    for name,expected in json.loads((out/'registered_before_reports.json').read_text())['inputs'].items():assert io.bind(io.ROOT/name)==expected,name
    io.verify(REG)
    io.save(out/'reading.json',dict(iteration='I-114',physical_complete=r['complete_no_physical_failure'],application_passed=r['performance_passed'],pages=3,scope='No newphysics/controllerimprovement claim. SourcePNGpages are previews, not actualPDF raster review.'))
    io.save(out/'artifact_manifest.json',{path.name:io.bind(path) for path in out.iterdir() if path.is_file()})
    print(str(pdf))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--register',action='store_true');parser.add_argument('--report',type=Path);parser.add_argument('--comparison',type=Path);parser.add_argument('--output',type=Path)
    a=parser.parse_args();register() if a.register else run(a)
