"""Setup guard contracts: reject wrong metadata/OBJ without physical stepping."""
from pathlib import Path
import importlib.util
import json
import pytest

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i109_mesh_guard_test',HERE/'mesh_contract.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


@pytest.mark.parametrize('fixture_id',['flat','ramp','bank'])
def test_canonical_world_matches_frozen_expected_mesh(fixture_id):
    info=json.loads((HERE/'canonical_mesh_stage01/worlds'/fixture_id/'world_info.json').read_text())
    result=m.verify_generated_mesh(fixture_id,info)
    assert result['exact_canonical_mesh']


def test_wrong_resolution_is_rejected_before_episode():
    info=json.loads((HERE/'canonical_mesh_stage01/worlds/flat/world_info.json').read_text())
    info['cell_m']*=2.
    with pytest.raises(AssertionError,match='metadata differs: cell_m'):
        m.verify_generated_mesh('flat',info)


def test_same_metadata_with_changed_mesh_bytes_is_rejected(tmp_path):
    info=json.loads((HERE/'canonical_mesh_stage01/worlds/flat/world_info.json').read_text())
    physical=Path(info['mesh']);changed=tmp_path/'altered.obj'
    changed.write_bytes(physical.read_bytes()+b'\n# changed\n')
    info['mesh']=str(changed)
    with pytest.raises(AssertionError,match='physical mesh differs'):
        m.verify_generated_mesh('flat',info)
