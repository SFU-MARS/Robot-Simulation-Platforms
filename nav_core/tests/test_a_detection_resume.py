"""Resumption cannot silently reuse changed scientific inputs or absent fields."""
from copy import deepcopy
import json
import pytest
from benchmarks.a_detection_certificate import validate_resume
from benchmarks.a_theory_validation import sha


def record(tmp_path):
    archive=tmp_path/'old_runner.py';archive.write_text('# original orchestration\n')
    digest=sha(archive)
    (tmp_path/'source_archive.json').write_text(json.dumps({
        'benchmarks/a_detection_certificate.py':{'sha256':digest,'path':archive.name}}))
    source=dict(code={'benchmarks/a_detection_certificate.py':'new-runner','kernel.py':'same-kernel'},
                assets={'v0':'same-v0'},baselines={'case':'same-grid'})
    old=deepcopy(source);old['code']['benchmarks/a_detection_certificate.py']=digest
    result=dict(id='burger_A01',settings={'tolerance':1e-11},source=old,comparisons={})
    (tmp_path/'burger_A01.npz').write_bytes(b'fixture')
    return result,source


def test_archived_runner_allows_completed_result_reuse(tmp_path):
    result,source=record(tmp_path)
    validate_resume(result,source,result['settings'],tmp_path)


@pytest.mark.parametrize('group,key',[('code','kernel.py'),('assets','v0'),('baselines','case')])
def test_changed_scientific_inputs_reject_resume(tmp_path,group,key):
    result,source=record(tmp_path);source[group][key]='changed'
    with pytest.raises(ValueError,match='mismatch'):
        validate_resume(result,source,result['settings'],tmp_path)


def test_tampered_archive_rejects_resume(tmp_path):
    result,source=record(tmp_path);(tmp_path/'old_runner.py').write_text('changed')
    with pytest.raises(ValueError,match='archive'):
        validate_resume(result,source,result['settings'],tmp_path)


def test_missing_slices_or_changed_tolerance_reject_resume(tmp_path):
    result,source=record(tmp_path)
    with pytest.raises(ValueError,match='settings'):
        validate_resume(result,source,{'tolerance':1e-6},tmp_path)
    (tmp_path/'burger_A01.npz').unlink()
    with pytest.raises(ValueError,match='slices'):
        validate_resume(result,source,result['settings'],tmp_path)
