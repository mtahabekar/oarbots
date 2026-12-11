"""A follow-up dependency fix upgrades reviewed patches without resetting unrelated local work."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest


def git(repo,*args):
    return subprocess.run(['git','-C',str(repo),*args],check=True,text=True,capture_output=True).stdout


@pytest.fixture
def upgrade(tmp_path,monkeypatch):
    root=tmp_path;repo=root/'src/dep';repo.mkdir(parents=True);patches=root/'patches';patches.mkdir()
    git(repo,'init','-q');(repo/'a').write_text('base a\n');(repo/'b').write_text('base b\n')
    git(repo,'add','a','b');git(repo,'-c','user.name=Fixture','-c','user.email=fixture@example.invalid','commit','-qm','base')
    revision=git(repo,'rev-parse','HEAD').strip()
    for name,file in [('base.patch','a'),('follow.patch','b')]:
        path=repo/file;before=path.read_text();path.write_text('fixed '+file+'\n')
        (patches/name).write_text(git(repo,'diff','--',file));path.write_text(before)
    (patches/'manifest.json').write_text(json.dumps({'dep':dict(revision=revision,patch='base.patch',additional_patches=['follow.patch'])}))
    spec=importlib.util.spec_from_file_location('dependency_patch_fixture',Path(__file__).resolve().parents[1]/'scripts/apply_dependency_patches.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module,'__file__',str(root/'scripts/apply_dependency_patches.py'))
    def run(check=False):
        monkeypatch.setattr(sys,'argv',['patch','--workspace-src',str(root/'src')]+(['--check'] if check else []))
        module.main()
    return repo,patches,run


def test_fresh_apply_and_idempotence(upgrade):
    repo,_,run=upgrade;run();run()
    assert (repo/'a').read_text()=='fixed a\n' and (repo/'b').read_text()=='fixed b\n'


def test_previously_reviewed_patch_upgrades_and_preserves_user_work(upgrade):
    repo,patches,run=upgrade;git(repo,'apply',str(patches/'base.patch'))
    (repo/'user_notes').write_text('keep this local work\n');run()
    assert (repo/'a').read_text()=='fixed a\n' and (repo/'b').read_text()=='fixed b\n'
    assert (repo/'user_notes').read_text()=='keep this local work\n'


def test_followup_conflict_fails_before_applying_anything(upgrade):
    repo,_,run=upgrade;(repo/'b').write_text('user selected b\n')
    with pytest.raises(SystemExit,match='conflicts with local changes'):run()
    assert (repo/'a').read_text()=='base a\n' and (repo/'b').read_text()=='user selected b\n'


def test_dry_run_is_read_only(upgrade):
    repo,_,run=upgrade;run(check=True)
    assert (repo/'a').read_text()=='base a\n' and (repo/'b').read_text()=='base b\n'
