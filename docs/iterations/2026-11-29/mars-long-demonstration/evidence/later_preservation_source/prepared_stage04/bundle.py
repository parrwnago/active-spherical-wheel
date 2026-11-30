"""Copy final I114 media, teaching notes and reports after root delivery GO.

The final publication manifest selects video/PDF products; clocks, route length,
row count and product count are never inherited from the superseded short tour.
"""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import hashlib
import json
import shutil
import zipfile
from evidence_io import BASE, ROOT, ITERATION, bind, check_inventory, inventory, load, regular_files, relative, report_cases, resolve_publication, save, verify_root_go


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--docs', type=Path, default=ROOT / 'docs/iterations/2026-11-29/mars-long-demonstration')
    parser.add_argument('--protocol', type=Path, default=BASE / 'protocol/frozen_stage01/protocol.json')
    parser.add_argument('--primary', type=Path, default=BASE / 'evaluation/completed_stage01/report.json')
    parser.add_argument('--independent', type=Path, default=BASE / 'verification/completed_stage01/report.json')
    parser.add_argument('--comparison', type=Path, default=BASE / 'verification/comparison_stage01/report.json')
    parser.add_argument('--sections', type=Path, default=BASE / 'evaluation/completed_stage01/sections.json')
    parser.add_argument('--publication-manifest', type=Path, default=BASE / 'publication/final_manifest.json')
    parser.add_argument('--root-go', type=Path, default=Path(__file__).resolve().parent / 'root_delivery_go_stage01.json')
    parser.add_argument('--extra-note', type=Path, action='append', default=[])
    parser.add_argument('--output', type=Path, default=ROOT / 'results/I114-Mars-long-demonstration-presentation-20261129')
    args = parser.parse_args()
    verify_root_go(args.root_go)
    docs, output = args.docs.resolve(), args.output.resolve()
    archive, receipt = output.with_suffix('.zip'), output.with_suffix('.receipt.json')
    invariance = output.with_suffix('.invariance.json')
    if output.is_relative_to(BASE) or any(path.exists() for path in [output, archive, receipt, invariance]):
        raise FileExistsError('Use a fresh delivery destination outside immutable study BASE')
    protocol = load(args.protocol)
    jobs = {job['job_id']: job for job in protocol['runner_settings']['jobs']}
    curation = load(docs / 'curation_receipt.json')
    primary = load(args.primary)
    cases = report_cases(primary, jobs)
    if curation.get('iteration') != ITERATION or not curation.get('all_frozen_cases_retained') or not curation.get('raw_existing_files_unchanged'):
        raise ValueError('Successful closed I114 curation required')
    if curation['frozen_protocol']['sha256'] != bind(args.protocol)['sha256']:
        raise ValueError('Curated protocol differs from delivery protocol')
    publication, resolved = resolve_publication(args.publication_manifest)
    movies = sorted(path for path in resolved.values() if path.suffix.lower() == '.mp4')
    pdfs = sorted(path for path in resolved.values() if path.suffix.lower() == '.pdf')
    if len(movies) != curation['video_products'] or len(pdfs) != curation['final_pdf_products'] or not movies or not pdfs:
        raise ValueError('All final bound media products must match the curation receipt')
    if any(not path.is_relative_to(BASE) for path in movies + pdfs):
        raise ValueError('Final video/PDF payloads must remain inside the study BASE')
    study_inventory = inventory(regular_files(BASE))
    curation_registration = load(docs / 'curation_registration.json')
    if study_inventory != curation_registration['original_study_files']:
        raise AssertionError('Study file set or bytes changed after curation')
    for key in ['external_registered_inputs', 'preservation_sources_and_setup', 'later_post_record_assessment_files']:
        check_inventory(curation_registration[key])
    chosen, provenance = {}, {}

    def choose(source, target):
        source = Path(source).resolve()
        if target in chosen:
            raise ValueError('Duplicate portable target: ' + target)
        chosen[target] = source
        provenance[target] = dict(source=relative(source), **bind(source))

    for source in movies:
        choose(source, 'videos/' + source.name)
    declared_pdf = publication.get('pdf')
    main_pdf = resolved.get(declared_pdf) if declared_pdf else None
    if main_pdf is None and len(pdfs) == 1:
        main_pdf = pdfs[0]
    if main_pdf not in pdfs:
        raise ValueError('Final manifest must uniquely select the main findings PDF')
    choose(main_pdf, main_pdf.name)
    for source in pdfs:
        if source != main_pdf:
            choose(source, 'reports/additional_publication_pdf/' + source.parent.name + '/' + source.name)
    notes = [
        (docs / 'README.md', 'notes/STUDY_README.md'),
        (ROOT / 'README.md', 'notes/repository/README.md'),
        (ROOT / 'ITERATION_LOG.md', 'notes/ITERATION_LOG.md'),
        (ROOT / 'docs/CHATGPT_CONTROL_CONTEXT.md', 'notes/CHATGPT_CONTROL_CONTEXT.md'),
        (ROOT / 'docs/TEAMMATE_HANDOFF.md', 'notes/TEAMMATE_HANDOFF.md'),
        (ROOT / 'docs/iterations/2026-11-29/README.md', 'notes/PRESENTATION_NOTES.md'),
        (ROOT / 'docs/iterations/2026-11-29/REPRODUCE.md', 'notes/REPRODUCE.md'),
    ]
    reports = [
        (args.protocol, 'reports/frozen_protocol.json'),
        (args.primary, 'reports/primary.json'), (args.independent, 'reports/independent.json'),
        (args.comparison, 'reports/comparison.json'),
        (args.sections, 'reports/observed_sections.json'),
        (args.publication_manifest, 'reports/publication_manifest.json'),
        (docs / 'curation_receipt.json', 'reports/curation_receipt.json'),
        (docs / 'curation_registration.json', 'reports/curation_registration.json'),
        (docs / 'manifest.json', 'reports/compact_manifest.json'),
        (docs / 'source_manifest.json', 'source/source_manifest.json'),
        (docs / 'exact_sources.tar.gz', 'source/exact_sources.tar.gz'),
    ]
    for source, target in notes + reports:
        choose(source, target)
    # QA and observed-section evidence are selected from the final closed manifest.
    for index, (name, source) in enumerate(sorted(resolved.items())):
        if source.name == 'report.json' and any(token in name for token in ['qa_', 'review', 'coverage']):
            choose(source, 'reports/publication_audit_' + str(index) + '.json')
    for source in args.extra_note:
        source = source.resolve()
        target = 'guides/' + source.name if source.suffix.lower() == '.pdf' else 'notes/repository/' + relative(source)
        choose(source, target)
    for source in regular_files(Path(__file__).resolve().parent):
        if source.suffix == '.py' and source.parent == Path(__file__).resolve().parent:
            choose(source, 'reproduction/later_preservation_source/' + source.name)
    output.mkdir(parents=True, exist_ok=False)
    save(output / 'delivery_registration.json', dict(iteration=ITERATION, utc=datetime.now(timezone.utc).isoformat(),
         executed_bundle_source=dict(path=relative(Path(__file__)), **bind(Path(__file__))),
         root_go=dict(path=relative(args.root_go), **bind(args.root_go)), selected_inputs=provenance,
         scope='Later byte-for-byte delivery copy after final docs and closed curation. All media from final manifest, including failures. No physics, controller adoption, new metrics or physical parity lead. Dense raw archive remains separate.'))
    for target, source in chosen.items():
        path = output / target
        path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, path)
        if bind(path) != {key: provenance[target][key] for key in ['bytes', 'sha256']}:
            raise AssertionError('Delivery copy differs: ' + target)
    rows = []
    for name, case in cases.items():
        failed = ', '.join(item['name'] for item in case['performance_checks'] if not item['passed']) or 'none'
        rows.append('| ' + name + ' | ' + ('yes' if case['complete_no_physical_failure'] else 'no') + ' | ' + ('PASS' if case['performance_passed'] else 'FAIL') + ' | ' + failed + ' |')
    route_summaries = '\n'.join('- `' + name + '`: ' + str(spec.get('length_m', 'see protocol')) + ' m planned, frozen physical end ' + str(jobs[name]['physical_stop_s']) + ' s.' for name, spec in protocol['route_specs'].items())
    findings = '- ' + main_pdf.name + ' (main PDF selected by the final publication manifest)'
    later_diagnostic = publication.get('later_posthoc_diagnostic')
    diagnostic_note = ('\n\nThe final manifest explicitly identifies a later posthoc diagnostic selected after the physical outcomes. It is included for inspection and is not part of the original predeclared video plan or a favorable comparison. See reports/publication_manifest.json for its exact window, source and selection scope.' if later_diagnostic else '')
    (output / 'README.md').write_text('''# I114 longer native Mars demonstration

Start with the findings PDF(s) and videos/:
''' + findings + '\n\n' + route_summaries + diagnostic_note + '''

This is the geometry-selected native Mars tour using the retained LQR, momentum observer, inferred-contact feedforward and existing120ms current-plane geometric preparation. No camera, SLAM, MPC, heading helper or new controller is added. Shaft phase starts at−1rad; heading remains free. Original design/model templates and gains retain0.30m/s belt limits; live operating belt bounds are0.60m/s simulation assumptions.

Videos display recorded Gazebo Harmonic/DART poses on actual physical terrain/feature geometry; MuJoCo supplies display only. Exact speeds, windows, camera and frame counts are defined by the bundled publication manifest. All fixed products and observed failures remain. Static terrain labels describe the planned route; actual observed section coverage is separate and does not establish loaded feature contact or uninterrupted traversal.

Completion and the twelve unchanged application criteria are separate. Goal proximity alone is not full-platform rotation settling.

| Case | Physical completion | All12 criteria | Failed criteria |
|---|---|---|---|
''' + '\n'.join(rows) + '''

notes/ contains current control explanations, handoff, reproduction and full iteration history. Their repository-relative links are intended for the project repository. source/ preserves exact protocol bindings, historical rejected/superseded/failed stages and separately labeled code outside the physical protocol. reports/ contains the final numeric/integrity/publication records, including observed_sections.json with the separately measured spatial-bin/section coverage evidence. That descriptive proximity evidence is not proof of loaded feature contact or uninterrupted traversal. Source-file counts are not test counts or proof every file executed.

The superseded short-tour candidates, finite-difference tolerance correction and metadata FileExists setup history remain in the compact/full raw study. They are not successful physical experiments. Source/runtime/registration/failure metadata for later outside-BASE reading, diagnostic selection and PDF qualification are explicitly preserved and labeled outside the physical preregistration. No new physical all50 parity lead was requested; software reference/AST checks against earlier recordings have their own narrower scope.

This portable review package is not a complete software environment or dense rollout restore. RAW_EVIDENCE_LOCATION.json identifies the separate full local raw archive and hash. Exact archive members have been verified. Existing stages are immutable; restore recorded paths for reproductions and choose fresh outputs for additional work. AI assisted orchestration, implementation, analysis, rendering and documentation; presentation authors should inspect the evidence and explain the equations themselves.
''')
    save(output / 'RAW_EVIDENCE_LOCATION.json', dict(full_local_archive=curation['full_local_archive'],
         scope='Dense arrays, generated native worlds, all original failed/superseded stages and full media remain in this separate local archive. The presentation ZIP does not duplicate dense NPZ/NPY/OBJ payloads.'))
    payload = {str(path.relative_to(output)): bind(path) for path in regular_files(output)}
    save(output / 'MANIFEST.json', dict(files=payload, scope='All selected copied bytes checked; manifest excludes itself and subsequently written SHA256SUMS.'))
    (output / 'SHA256SUMS').write_text(''.join(value['sha256'] + '  ' + name + '\n' for name, value in payload.items()))
    zip_inventory = {str(path.relative_to(output)): bind(path) for path in regular_files(output)}
    for target, source in chosen.items():
        if bind(source) != {key: provenance[target][key] for key in ['bytes', 'sha256']}:
            raise AssertionError('Selected source changed during packaging: ' + target)
    with zipfile.ZipFile(archive, 'x', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as stream:
        for name in zip_inventory:
            stream.write(output / name, arcname=name)
    with zipfile.ZipFile(archive) as stream:
        if len(stream.infolist()) != len(zip_inventory) or set(stream.namelist()) != set(zip_inventory):
            raise AssertionError('ZIP member inventory differs')
        for name, value in zip_inventory.items():
            data = stream.read(name)
            if len(data) != value['bytes'] or hashlib.sha256(data).hexdigest() != value['sha256']:
                raise AssertionError('ZIP payload differs: ' + name)
    if inventory(regular_files(BASE)) != study_inventory:
        raise AssertionError('Study changed during delivery')
    for key in ['external_registered_inputs', 'preservation_sources_and_setup', 'later_post_record_assessment_files']:
        check_inventory(curation_registration[key])
    save(invariance, dict(iteration=ITERATION, study_files=len(study_inventory), all_study_bytes_unchanged=True,
         external_inputs=len(curation_registration['external_registered_inputs']), later_preservation_sources=len(curation_registration['preservation_sources_and_setup']),
         later_post_record_assessment_files=len(curation_registration['later_post_record_assessment_files']),
         all_bound_input_bytes_unchanged=True, all_selected_root_docs_unchanged=True, no_physics=True))
    value = dict(iteration=ITERATION, directory=relative(output), zip=dict(path=relative(archive), **bind(archive)),
         regular_members=len(zip_inventory), all_member_hashes_verified=True, source_inputs_unchanged=True,
         videos=len(movies), findings_pdfs=len(pdfs), full_raw_archive_separate=True, no_new_physical_parity_lead=True, no_physics=True,
         main_pdf=dict(source=relative(main_pdf), **bind(main_pdf)), later_posthoc_diagnostic_explicit=bool(later_diagnostic),
         invariance=dict(path=relative(invariance), **bind(invariance)))
    save(receipt, value)
    print(json.dumps(value, indent=2))


if __name__ == '__main__':
    main()
