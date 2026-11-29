"""I99 fixed media selection only; renderer implementation separately bound later."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,shutil
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent

def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())

def main():
 out=HERE/'selection_stage01';out.mkdir(exist_ok=False)
 selection=dict(iteration='I-99',utc=datetime.now(timezone.utc).isoformat(),new_outcome_arrays_read=False,
  scope='Selection/behavior specification frozen now; final renderer implementation will be separately source-registered before reading new arrays. No claim renderer code already existed before physics.',
  full=dict(panels=['N','H'],physical_window_s=[0.,133.],fps=20,speed=2.,frames=1331,source_grid_physical_s=.1,goal_hold_s=[123.,133.]),
  gap_followup=dict(panels=['N','G','H'],physical_window_s=[27.,45.],fps=20,speed=1.,frames=361,source_grid_physical_s=.05),
  planned_paths=dict(N='results/gap_coordinated_recovery_20261129/campaign/eight_p090_N',H='results/gap_coordinated_recovery_20261129/campaign/eight_p090_H',G='results/gap_recovery_and_reference_20261128/campaign_stage02/eight_p090_G'),
  timing='Eachpanel usesactual savedcommand_held_after_row. OldG45terminalnewcommandUNHELD; N/H45nonterminal when133completed. Never fabricateGposesafter45.',
  telemetry='Hraw/current/used desired-up and .2scontrolnormal, Gpostureoffset, holdingcommanddifference, actualpressure,lastheldmotor/beltinputs, path/speed/bodytilt/fullangular/caps. Physicalsolvedcontacts diagnostic-only.',
  camera='Shared fixed world-up camera covers allactual/planned extents; rawfourbody111geom modelchecked; Gazebo/DART recordedposes only, MuJoCo display with integration forbidden.',
  early_stop='Allplannedwindowsretained. Missingpoststopstate isblackpanel withactualstopclock/status and NO RECORDED DATA, never frozen/syntheticrecovery. LastemittedcommandatstopUNHELD, independentlyperpanel.',
  no_adoption_claim=True,no_outcome_selected_cuts=True)
 sources=[Path(__file__).resolve(),ROOT/'results/gap_hold_probe_20261128/publication/render.py',ROOT/'results/gap_drive_strength_20261129/publication/render.py']
 selection['existing_source_bindings']={str(p.relative_to(ROOT)):bind(p) for p in sources}
 (out/'selection.json').write_text(json.dumps(selection,indent=2)+'\n');shutil.copy2(Path(__file__),out/'register_selection.py')
 print(json.dumps(dict(path=str(out/'selection.json'),**bind(out/'selection.json'))))
if __name__=='__main__':main()
