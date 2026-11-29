"""Build an explicit I90 PDF/report/context review bundle."""
from pathlib import Path
from datetime import datetime,timezone
import hashlib,json,zipfile
ROOT=Path(__file__).resolve().parents[3]
BASE=Path(__file__).resolve().parents[1]
DOC=ROOT/'docs/iterations/2026-11-28/local-balance-response'


def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def main():
    out=BASE/'curation/review_bundle_stage01';out.mkdir(exist_ok=False)
    files=[p for p in DOC.rglob('*') if p.is_file()]
    files += [ROOT/'ITERATION_LOG.md',ROOT/'docs/TEAMMATE_HANDOFF.md',ROOT/'docs/CHATGPT_CONTROL_CONTEXT.md',ROOT/'docs/iterations/2026-11-28/README.md',BASE/'README.md']
    inventory={str(p.relative_to(ROOT)):binding(p) for p in sorted(set(files))}
    manifest=out/'bundle_manifest.json';manifest.write_text(json.dumps(dict(iteration='I-90',utc=datetime.now(timezone.utc).isoformat(),files=inventory,scope='Compact PDF, reports, plots, exact source stages, handoff/context and iteration history. Original arrays/model assets are in the separately named raw archive.'),indent=2,sort_keys=True)+'\n')
    archive=out/'I90-local-balance-model.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        z.writestr('START_HERE.txt','Open docs/iterations/2026-11-28/local-balance-response/README.md.\nThis is an offline model-adequacy result. No candidate controller or new Gazebo trajectory was run.\nKeep folder structure for relative links; older history links require the full repository.\n')
        z.write(manifest,'bundle_manifest.json')
        for name in inventory:z.write(ROOT/name,name)
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None
        for name,b in inventory.items():
            data=z.read(name);assert len(data)==b['bytes'] and hashlib.sha256(data).hexdigest()==b['sha256'],name
    result=dict(iteration='I-90',archive=binding(archive),verified_members=len(inventory)+2,CRC_and_SHA256_passed=True)
    (out/'verification.json').write_text(json.dumps(result,indent=2,sort_keys=True)+'\n');print(json.dumps(dict(path=str(archive.relative_to(ROOT)),**result)))


if __name__=='__main__':main()
