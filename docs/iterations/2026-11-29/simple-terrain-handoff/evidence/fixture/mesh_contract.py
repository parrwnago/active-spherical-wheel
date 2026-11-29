"""Setup-only exact physical mesh contract; never call from online control."""
import hashlib
import json
from pathlib import Path

HERE=Path(__file__).resolve().parent


def verify_generated_mesh(fixture_id,world_info):
    expected=json.loads((HERE/'mesh_expectations.json').read_text())[fixture_id]
    for key in ['ground','bounds','cell_m','vertices','terrain']:
        if world_info.get(key)!=expected[key]:
            raise AssertionError('Generated I109 world metadata differs: '+key)
    mesh=Path(world_info['mesh']);data=mesh.read_bytes();digest=hashlib.sha256(data).hexdigest()
    if len(data)!=expected['bytes'] or digest!=expected['sha256']:
        raise AssertionError('Generated I109 physical mesh differs from canonical static fixture')
    return dict(fixture_id=fixture_id,mesh=str(mesh),sha256=digest,bytes=len(data),
        exact_canonical_mesh=True,scope='Setup-only file hash/metadata, not command-time terrain information.')
