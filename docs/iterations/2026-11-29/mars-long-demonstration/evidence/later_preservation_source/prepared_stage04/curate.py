"""Preserve closed I114 source/data/media only after root curation GO.

No route length, row count, case count or physical clock is hard-coded here.
Performance failures are retained; valid closure, not acceptance, gates copying.
"""
from pathlib import Path
from datetime import datetime, timezone
import argparse
import shutil
import tarfile
from evidence_io import BASE, ROOT, ITERATION, add_regular, bind, check_inventory, frozen_bindings, inventory, load, regular_files, relative, report_cases, resolve_publication, save, verify_root_go, verify_tar

HERE = Path(__file__).resolve().parent


def registered_code_hashes():
    hashes = set()
    receipts = {}
    for path in BASE.rglob('*.json'):
        if 'source' in path.relative_to(BASE).parts or path.stat().st_size > 2 * 1024 * 1024:
            continue
        if path.name != 'registration.json' and not path.name.startswith('registered_before'):
            continue
        value = load(path)
        if not isinstance(value, dict):
            continue
        receipts[relative(path)] = bind(path)
        for key in ['sources', 'source', 'wrapper_source', 'runtime_source', 'source_sha256']:
            group = value.get(key, {})
            if isinstance(group, dict):
                values = [group] if isinstance(group.get('sha256'), str) else group.values()
                for item in values:
                    digest = item.get('sha256') if isinstance(item, dict) else item
                    if isinstance(digest, str):
                        hashes.add(digest)
        if isinstance(value.get('runtime_source_sha256'), str):
            hashes.add(value['runtime_source_sha256'])
    return hashes, receipts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, default=BASE / 'protocol/frozen_stage01/protocol.json')
    parser.add_argument('--campaign', type=Path, default=BASE / 'campaign')
    parser.add_argument('--coordinator-exit', type=Path, required=True)
    parser.add_argument('--closure-audit', type=Path, default=BASE / 'runner/closure_audit_stage01/report.json')
    parser.add_argument('--primary', type=Path, default=BASE / 'evaluation/completed_stage01/report.json')
    parser.add_argument('--independent', type=Path, default=BASE / 'verification/completed_stage01/report.json')
    parser.add_argument('--comparison', type=Path, default=BASE / 'verification/comparison_stage01/report.json')
    parser.add_argument('--publication-manifest', type=Path, default=BASE / 'publication/final_manifest.json')
    parser.add_argument('--publication-qa', type=Path, default=BASE / 'publication/qa_stage01/report.json')
    parser.add_argument('--root-go', type=Path, default=BASE / 'protocol/root_curation_go_stage01.json')
    parser.add_argument('--supplement', type=Path, action='append', default=[],
                        help='Additional outside-BASE post-record source/registration/setup files or directories to preserve')
    parser.add_argument('--output', type=Path, default=ROOT / 'docs/iterations/2026-11-29/mars-long-demonstration')
    parser.add_argument('--raw-archive', type=Path, default=ROOT / 'results/I114-Mars-long-demonstration-full-evidence-20261129.tar.gz')
    args = parser.parse_args()
    protocol, campaign = args.protocol.resolve(), args.campaign.resolve()
    declaration = load(protocol)
    if declaration.get('iteration') != ITERATION:
        raise ValueError('Frozen I114 protocol required')
    root_go = verify_root_go(args.root_go)
    sources, inputs = [frozen_bindings(declaration[key]) for key in ['source_sha256', 'input_sha256']]
    jobs = {job['job_id']: job for job in declaration['runner_settings']['jobs']}
    if not jobs or declaration['runner_settings'].get('lead_I109_all50_exact_required', False):
        raise ValueError('I114 uses no new physical parity lead')
    closures = {key: path.resolve() for key, path in [
        ('campaign_seal', campaign / 'outputs_sealed.json'), ('coordinator_exit', args.coordinator_exit),
        ('closure_audit', args.closure_audit), ('primary', args.primary), ('independent', args.independent),
        ('comparison', args.comparison), ('publication', args.publication_manifest),
        ('publication_qa', args.publication_qa), ('root_go', args.root_go)]}
    reports = {name: load(path) for name, path in closures.items()}
    primary, independent = [report_cases(reports[key], jobs) for key in ['primary', 'independent']]
    if any(not case.get('evidence_valid') for case in independent.values()):
        raise ValueError('Independent evidence-integrity checks must pass')
    if not reports['comparison'].get('all_agree') or not reports['comparison'].get('independent_integrity_pass'):
        raise ValueError('Closed primary/independent agreement required')
    if reports['coordinator_exit'].get('actual_observed_exit_code') != 0 or not reports['closure_audit'].get('passed'):
        raise ValueError('Actual successful coordinator and closed ledger audit required')
    qa = reports['publication_qa']
    if qa.get('passed') is not True and qa.get('result') != 'PASS':
        raise ValueError('Successful final media/reading QA required')
    publication, resolved = resolve_publication(args.publication_manifest)
    movies = [path for path in resolved.values() if path.suffix.lower() == '.mp4']
    pdfs = [path for path in resolved.values() if path.suffix.lower() == '.pdf']
    if not movies or not pdfs:
        raise ValueError('Final manifest must bind the complete video products and findings PDF')
    if any(not path.is_relative_to(BASE) for path in movies + pdfs):
        raise ValueError('Final video/PDF payloads must remain inside the study BASE')
    seal = reports['campaign_seal']
    if set(seal['jobs']) != set(jobs) or not seal['all_predeclared_cases_retained'] or not seal['no_retries']:
        raise ValueError('Every frozen case and its no-retry closure must remain')
    if seal.get('protocol_sha256') != bind(protocol)['sha256']:
        raise ValueError('Campaign seal protocol binding differs')
    for name, value in seal['files'].items():
        if bind(campaign / name) != value:
            raise ValueError('Sealed scientific artifact changed: ' + name)
    outcomes = {}
    for name, job in jobs.items():
        case = campaign / name
        value = load(case / 'outcome.json')
        observed = load(campaign / 'processes' / name / 'observed_exit.json')
        expected = ['recording_saved', 'integrity_passed', 'source_inputs_unchanged', 'native_output_policy_unchanged', 'completion_is_not_acceptance', 'no_default_change']
        if value.get('iteration') != ITERATION or value.get('job') != job or not all(value.get(key) for key in expected):
            raise ValueError('Correctly bound closed native case required: ' + name)
        if value.get('protocol_sha256') != bind(protocol)['sha256'] or observed['actual_observed_exit_code'] != 0:
            raise ValueError('Case exit/protocol integrity differs: ' + name)
        if not value['physical_horizon_reached'] and not value['physical_failure']:
            raise ValueError('Early termination needs its retained scientific failure reason')
        if value.get('lead_I109_all50_exact') is not None:
            raise ValueError('No new physical all50 parity is claimed in I114')
        outcomes[name] = value
    output, raw = args.output.resolve(), args.raw_archive.resolve()
    if output.is_relative_to(BASE) or raw.is_relative_to(BASE):
        raise ValueError('Curation output must be outside immutable study BASE')
    targets = [output / name for name in ['evidence', 'manifest.json', 'source_manifest.json', 'curation_registration.json', 'curation_receipt.json', 'exact_sources.tar.gz']] + [raw]
    if any(path.exists() for path in targets):
        raise FileExistsError('Prior curation is immutable; use a distinct stage/destination')
    original = regular_files(BASE)
    study_inventory = inventory(original)
    external = {name: value for name, value in inputs.items() if not (ROOT / name).resolve().is_relative_to(BASE)}
    preservation_files = regular_files(HERE)
    preservation_inventory = inventory(preservation_files)
    reading_default = ROOT / 'results/mars_long_demonstration_reading_20261129'
    supplement_roots = [reading_default, *args.supplement]
    later_files = set()
    for location in supplement_roots:
        location = location.resolve()
        if not location.exists():
            if location == reading_default:
                continue
            raise FileNotFoundError('Requested assessment supplement missing: ' + str(location))
        if not location.is_relative_to(ROOT) or location.is_relative_to(BASE) or location.is_relative_to(HERE):
            raise ValueError('Assessment supplements must be inside ROOT and outside study/preservation source directories')
        later_files.update(regular_files(location) if location.is_dir() else [location])
    later_files = sorted(later_files)
    later_inventory = inventory(later_files)
    raw_inventory = {**study_inventory, **external, **preservation_inventory, **later_inventory}
    save(output / 'curation_registration.json', dict(iteration=ITERATION, utc=datetime.now(timezone.utc).isoformat(),
         executed_curator=dict(path=relative(Path(__file__)), **bind(Path(__file__))), protocol=dict(path=relative(protocol), **bind(protocol)),
         closures={name: dict(path=relative(path), **bind(path)) for name, path in closures.items()},
         original_study_files=study_inventory, external_registered_inputs=external, preservation_sources_and_setup=preservation_inventory,
         later_post_record_assessment_files=later_inventory,
         scope='Later preservation only after closed physics, reports, media and root GO. Valid scientific failures remain. No controller adoption, new physics, metric change or physical parity repeat. Root README/global docs remain untouched.'))
    evidence = output / 'evidence'
    evidence.mkdir()
    selected = []
    allowed = {'.json', '.png', '.pdf', '.md', '.py', '.txt', '.log', '.diff', '.sh', '.yaml'}
    always = set(closures.values()) | {protocol}
    for source in original:
        rel = source.relative_to(BASE)
        if source.suffix.lower() not in allowed or ('source' in rel.parts):
            continue
        if source.stat().st_size > 2 * 1024 * 1024 and source not in always:
            continue
        if source.suffix == '.py' and len(rel.parts) > 2:
            continue
        target = evidence / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
        if bind(target) != study_inventory[relative(source)]:
            raise AssertionError('Compact copy differs')
        selected.append(target)
    for source in preservation_files:
        if source.suffix.lower() not in allowed:
            continue
        target = evidence / 'later_preservation_source' / source.relative_to(HERE)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
        if bind(target) != preservation_inventory[relative(source)]:
            raise AssertionError('Preservation source/setup copy differs')
        selected.append(target)
    text_metadata = {'.json', '.md', '.py', '.txt', '.log', '.diff', '.sh', '.yaml'}
    for source in later_files:
        if source.suffix.lower() not in allowed:
            continue
        if source.suffix.lower() not in text_metadata and source.stat().st_size > 2 * 1024 * 1024:
            continue
        target = evidence / 'later_post_record_assessment' / relative(source)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
        if bind(target) != later_inventory[relative(source)]:
            raise AssertionError('Outside-BASE reading/diagnostic source or metadata copy differs')
        selected.append(target)
    archive = output / 'exact_sources.tar.gz'
    source_inventory, duplicates = {}, {}
    known_hashes, consumer_registrations = registered_code_hashes()
    by_hash = {}
    with tarfile.open(archive, 'x:gz', compresslevel=6) as tar:
        for name, value in sorted(sources.items()):
            source = protocol.parent / 'source' / name
            if not source.is_file() or bind(source) != value:
                raise AssertionError('Frozen source snapshot differs: ' + name)
            member = 'registered_physical_protocol_source/' + name
            add_regular(tar, source, member)
            source_inventory[member], by_hash[value['sha256']] = value, member
        for name, value in sorted(inputs.items()):
            source = ROOT / name
            if source.suffix.lower() not in {'.py', '.json', '.md', '.txt', '.xml', '.yaml', '.diff'} or source.stat().st_size > 2 * 1024 * 1024:
                continue
            if value['sha256'] in by_hash:
                duplicates[name] = dict(**value, same_code_as=by_hash[value['sha256']])
                continue
            member = 'registered_input_metadata_or_history/' + name
            add_regular(tar, source, member)
            source_inventory[member], by_hash[value['sha256']] = value, member
        for source in sorted(BASE.rglob('*.py')):
            if '__pycache__' in source.parts:
                continue
            name, value = relative(source), bind(source)
            if value['sha256'] in by_hash:
                duplicates[name] = dict(**value, same_code_as=by_hash[value['sha256']])
                continue
            rel = source.relative_to(BASE)
            earlier = any(any(token in part for token in ['candidate', 'rejected', 'contracts_stage', 'registered_stage', 'development', 'failed']) for part in rel.parts)
            prefix = 'separately_registered_source_outside_physical_protocol/' if value['sha256'] in known_hashes else ('earlier_tested_or_superseded_source/' if earlier else 'source_outside_physical_protocol/')
            member = prefix + name
            add_regular(tar, source, member)
            source_inventory[member], by_hash[value['sha256']] = value, member
        for source in preservation_files:
            member = 'later_preservation_source/' + str(source.relative_to(HERE))
            add_regular(tar, source, member)
            source_inventory[member] = bind(source)
        for source in later_files:
            if source.suffix.lower() not in text_metadata:
                continue
            member = 'later_post_record_assessment_source_and_metadata/' + relative(source)
            add_regular(tar, source, member)
            source_inventory[member] = bind(source)
    source_count = verify_tar(archive, source_inventory)
    save(output / 'source_manifest.json', dict(files=source_inventory, identical_payloads_mapped_by_hash=duplicates,
         protocol_historical_source_bindings=declaration.get('historical_source_bindings', []), consumer_registrations=consumer_registrations,
         later_post_record_assessment_files=later_inventory,
         qualification='Frozen protocol source bindings are preserved once; file count is not execution or test coverage. Bound historical inputs and differing rejected/superseded/failed source remain. Source outside the physical protocol is labeled separately; consult its own registration for timing, without claiming it preceded physical outcomes. Outside-BASE reading/QA, explicitly posthoc diagnostic selection and text-only PDF qualification source/runtime/registration/failure metadata are included as later assessment evidence, never retroactively labeled part of the physical preregistration or original fixed video plan. Some generic reading helpers may have been prepared earlier; their own registrations state timing. Later preservation sources may include prepared but unexecuted helpers; executed curator is identified by curation registration. Full raw archive retains exact original paths and dense/video stages. This is not a complete environment installation.'))
    raw.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(raw, 'x:gz', compresslevel=6) as tar:
        for name, value in sorted(raw_inventory.items()):
            source = ROOT / name
            if bind(source) != value:
                raise AssertionError('File changed during preservation: ' + name)
            add_regular(tar, source, name)
    raw_count = verify_tar(raw, raw_inventory)
    check_inventory(raw_inventory)
    if {relative(path) for path in regular_files(BASE)} != set(study_inventory):
        raise AssertionError('Study file inventory changed during curation')
    compact = {str(path.relative_to(output)): bind(path) for path in selected}
    save(output / 'manifest.json', dict(files=compact, local_raw_archive=dict(path=relative(raw), **bind(raw))))
    receipt = dict(iteration=ITERATION, compact_files=len(compact), compact_bytes=sum(item['bytes'] for item in compact.values()),
         frozen_protocol=dict(path=relative(protocol), **bind(protocol)), frozen_source_files=len(sources), frozen_input_files=len(inputs),
         exact_source_archive=dict(path='exact_sources.tar.gz', **bind(archive), regular_members=source_count, all_member_hashes_verified=True),
         full_local_archive=dict(path=relative(raw), **bind(raw), regular_members=raw_count, all_member_hashes_verified=True),
         raw_existing_files_unchanged=True, all_frozen_cases_retained=True, case_count=len(jobs), completion_is_not_acceptance=True,
         later_post_record_assessment_files=len(later_inventory),
         no_new_physical_parity_lead=True, no_controller_or_default_change=True, no_new_physics_in_curation=True,
         video_products=len(movies), final_pdf_products=len(pdfs),
         scientific_cases={name: dict(physical_horizon_reached=value['physical_horizon_reached'], physical_failure=value['physical_failure'],
             recorded_rows=value['precision_rows'], integrity_passed=independent[name]['evidence_valid'], application_passed=primary[name]['performance_passed']) for name, value in outcomes.items()})
    save(output / 'curation_receipt.json', receipt)
    print(__import__('json').dumps(receipt, indent=2))


if __name__ == '__main__':
    main()
