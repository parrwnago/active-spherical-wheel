"""I109 applies the immutable I108 law from control row zero on new fixtures."""
from pathlib import Path
import importlib.util
import json
import hashlib

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
OLD = ROOT/'results/belt_handoff_continuity_20261129/feature/adapter.py'
OLD_DIR = OLD.parent
REGISTRATION = OLD_DIR/'frozen_stage01/registration_before_tests.json'
_frozen = json.loads(REGISTRATION.read_text())['files']
for _name in ['adapter.py','handoff.py','settings.json']:
    if hashlib.sha256((OLD_DIR/_name).read_bytes()).hexdigest() != _frozen[_name]['sha256']:
        raise ValueError('I109 requires immutable exact I108 feature source: '+_name)
spec = importlib.util.spec_from_file_location('_i109_immutable_i108_adapter', OLD)
old = importlib.util.module_from_spec(spec)
spec.loader.exec_module(old)


class FeatureAdapter(old.FeatureAdapter):
    def __init__(self, controller):
        super().__init__(controller)
        original = dict(self.settings)
        self.settings = json.loads((HERE/'settings.json').read_text())
        allowed = {'iteration', 'scope', 'variant', 'enable_control_index'}
        if set(self.settings) != set(original):
            raise ValueError('I109 feature setting keys must match I108 exactly')
        for key, value in original.items():
            if key not in allowed and self.settings.get(key) != value:
                raise ValueError('I109 may change only the explicitly declared enable setting')
        if self.settings['enable_control_index'] != 0:
            raise ValueError('I109 simple-fixture policy starts at row zero')
        if self.settings['iteration'] != 'I-109' or self.settings['variant'] != 'S0':
            raise ValueError('I109 S0 metadata required')
        self.policy = old.policy.BeltHandoff(self.settings)
        self.preserved = None
