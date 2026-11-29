"""I109 applies the immutable I108 law from control row zero on new fixtures."""
from pathlib import Path
import importlib.util
import json

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
OLD = ROOT/'results/belt_handoff_continuity_20261129/feature/adapter.py'
spec = importlib.util.spec_from_file_location('_i109_immutable_i108_adapter', OLD)
old = importlib.util.module_from_spec(spec)
spec.loader.exec_module(old)


class FeatureAdapter(old.FeatureAdapter):
    def __init__(self, controller):
        super().__init__(controller)
        original = dict(self.settings)
        self.settings = json.loads((HERE/'settings.json').read_text())
        allowed = {'iteration', 'scope', 'enable_control_index'}
        for key, value in original.items():
            if key not in allowed and self.settings.get(key) != value:
                raise ValueError('I109 may change only the explicitly declared enable setting')
        if self.settings['enable_control_index'] != 0:
            raise ValueError('I109 simple-fixture policy starts at row zero')
        self.policy = old.policy.BeltHandoff(self.settings)
        self.preserved = None
