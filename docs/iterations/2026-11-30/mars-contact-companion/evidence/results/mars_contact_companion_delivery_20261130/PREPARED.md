# I115 lightweight companion-view preservation

Prepared outside both the new study BASE and every old I114 directory. No
physics, encoding, preservation or ZIP command has run. Exact preparation source
and CLI receipt are in `prepared_stage01/`; these are not behavioral tests.
`prepared_stage02/` preserves the before/after source for audit
`inputs_and_source`, exact current/snapshot config.json, ZIP-only derived data,
optional final notes and the exposed-versus-prepared gold-marker qualification.
`prepared_stage03/` preserves actual dict/list/path descriptor compatibility
checks against all143 final files and229 merged current registration bindings,
including both old input MP4s. `prepared_stage04/` adds explicit `--still`
selection so compact evidence keeps reviewed encoded frames and one initial
smoke rather than duplicate QA PNGs and every smoke iteration. All earlier
stage metadata/source remain preserved; original images are not deleted.

Minimum closure before compact preservation: field/frame/timing audit suitable
for the displayed labels, final media decode/schedule/hash QA, final manifest,
exact renderer/audit registration and reused saved-I114 data/model/video inputs.
The audit and QA should expose `passed: true` or `result: PASS` for provenance
and display validity, not a claim the estimator is accurate or contact is known.

After root GO and all new-view writers stop:

```bash
.venv/bin/python results/mars_contact_companion_delivery_20261130/deliver.py compact \
  --manifest FINAL_MANIFEST.json --field-audit FIELD_FRAME_AUDIT.json \
  --qa MEDIA_QA.json --root-go ROOT_PRESERVATION_GO.json \
  --registration RENDERER_REGISTRATION.json --registration AUDIT_REGISTRATION.json
```

Pass any additional exact reused inputs with `--reuse-input PATH`, required
semantic sidecars/stills/reports with `--evidence PATH`, and audit source outside
the new BASE with `--source PATH`. Final renderer/audit `sources`/`inputs` tables
are resolved and checked directly. Optional `--protect PATH` fingerprints an
older archive before and after copying without including it. New BASE source,
JSON/metadata and selected encoded stills are preserved; videos remain local.
Use repeated `--still PATH` to choose a reviewed subset from the final manifest;
all manifest member hashes are still checked before that image selection.
No large physical-protocol re-freeze or old raw archive recopy is performed.

Default compact destination is
`docs/iterations/2026-11-30/mars-contact-companion/`. The helper leaves the
root-authored study README, iteration log and dated notes untouched. It creates
new exact-source/checksum/provenance evidence and refuses existing outputs.
Derived semantic JSON can be included explicitly, without dropping it for a
size threshold. Frame audit must distinguish logged truth, observer-equivalent
information and offline reconstructed mapped geometric candidates; preparation
weights must not be described as probabilities.

After root's final README and separate delivery GO:

```bash
.venv/bin/python results/mars_contact_companion_delivery_20261130/deliver.py zip \
  --root-go ROOT_DELIVERY_GO.json \
  --extra-payload results/mars_contact_companion_20261130/audit/derived_stage01/points.npz \
  --extra-note ITERATION_LOG.md \
  --extra-note docs/iterations/2026-11-30/README.md
```

The fresh ZIP defaults to
`results/I115-Mars-contact-companion-presentation-20261130.zip`. It contains new
MP4 products, selected stills, the final study README, field/semantic/QA records,
new exact source and member checksums. Original I114 inputs remain separately
identified by path/hash. Every copied byte, new-source archive member and ZIP
member is checked. Existing compact/new-media/reused/protected bytes must remain
unchanged; no old I114 files are written.

The derived6.18MB `points.npz` goes into ZIP `data/` only, not Git compact
evidence. Its bytes are bound before copying, rechecked afterward and verified
inside the ZIP. It supports inspection of the new overlays without the old
large precision NPZ; original model/video dependencies remain separately
identified. Optional notes follow the same before/after/member checks.

Final gold semantics: solid gold means exposed mapped geometry; dashed gold
means positive recorded preparation weight but not geometrically exposed.
The latter was previously hidden by an exposed-only display mask; root's
`protocol/render_selection_qualification_stage01.json` preserves the sampled
914/1098-pair observation and scope. This is an overlay-selection correction,
not new physics or a probability model. Horizons are capped at120ms and mapping
uses each future/current patch pose, not only a root-body pose.
