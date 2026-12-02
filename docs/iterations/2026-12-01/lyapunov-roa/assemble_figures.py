"""Combine the two reviewed I-118 vector figures without changing their pages."""
import hashlib
import json
from pathlib import Path

from pypdf import PdfReader, PdfWriter

BASE = Path(__file__).resolve().parent
INPUTS = [BASE / 'local_lyapunov_stage02/lyapunov_function.pdf',
          BASE / 'empirical_diagram/stage02/empirical_recovery_region.pdf']
OUTPUT = BASE / 'lyapunov_and_recovery.pdf'


def binding(path):
    return dict(path=str(path.relative_to(BASE)), bytes=path.stat().st_size,
                sha256=hashlib.sha256(path.read_bytes()).hexdigest())


assert not OUTPUT.exists(), 'Preserve existing delivery; use a separately named revision.'
writer = PdfWriter()
for path in INPUTS:
    reader = PdfReader(path)
    assert len(reader.pages) == 1
    writer.add_page(reader.pages[0])
writer.add_metadata({'/Title': 'Local Lyapunov analysis and measured recovery region',
                     '/Subject': 'I-118; local linear certificate and separate finite-time simulation evidence'})
with OUTPUT.open('xb') as stream:
    writer.write(stream)
reader = PdfReader(OUTPUT)
assert len(reader.pages) == 2
assert 'Lyapunov' in reader.pages[0].extract_text()
assert 'Measured recovery' in reader.pages[1].extract_text()
manifest = dict(iteration='I-118', operation='Concatenate reviewed vector PDF pages; no resampling or new experiments',
                inputs=[binding(p) for p in INPUTS], output=binding(OUTPUT),
                source=binding(Path(__file__).resolve()), verified_page_count=2)
(BASE / 'delivery_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
print(json.dumps(manifest, indent=2))
