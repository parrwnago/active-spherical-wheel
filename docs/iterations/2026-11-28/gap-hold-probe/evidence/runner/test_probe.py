"""I94 surgical-hook and inherited-prefix checks; no physics."""
from pathlib import Path
import importlib.util
import sys
import numpy as np
import pytest

P=Path(__file__).resolve().parent/'run_probe.py'
spec=importlib.util.spec_from_file_location('_i94_contracts',P)
r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)


@pytest.mark.parametrize('variant,t,v,hold,expected',[
    ('native',30.,[.02,0.],True,False),('release',24.995,[.02,0.],True,False),
    ('release',25.,[.02,0.],True,True),('release',39.995,[.02,0.],True,True),
    ('release',40.,[.02,0.],True,False),('release',30.,[.01,0.],True,False),
    ('release',30.,[.02,0.],False,False),('release',30.,[0.,0.],True,False)])
def test_exact_surgery_boundary(variant,t,v,hold,expected):
    assert r.suppress(variant,t,v,hold) is expected


def test_unknown_arm_rejected():
    with pytest.raises(ValueError):r.suppress('retuned',30.,[.02,0.],True)


def test_native_prefix_mask_contract(tmp_path):
    old={f'field{i}':np.arange(7,dtype=np.float64) for i in range(77)}
    old.update(time_s=np.arange(7)*.005,command_held_after_row=np.array([True]*6+[False]))
    new={key:value[:4].copy() for key,value in old.items()};new['command_held_after_row'][-1]=False
    oldfile=tmp_path/'old.npz';newfile=tmp_path/'new.npz';np.savez(oldfile,**old);np.savez(newfile,**new)
    from unittest.mock import patch
    with patch.object(r,'BASELINE',oldfile),patch.dict(r.SETTINGS,expected_precision_rows=4):
        assert r.compare_native(newfile)['passed']
        new['field1'][2]+=1.;np.savez(newfile,**new)
        assert not r.compare_native(newfile)['passed']
