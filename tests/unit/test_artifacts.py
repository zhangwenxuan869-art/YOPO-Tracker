import json

import pytest

from experiments.artifacts import main


def test_manifest_detects_changes_missing_and_extra_files(tmp_path):
    evidence = tmp_path / "report.md"
    evidence.write_text("observed result\n")
    argv = ["--stage-dir", str(tmp_path)]
    assert main(["create", *argv]) == 0
    assert main(["verify", *argv]) == 0
    evidence.write_text("different result\n")
    with pytest.raises(ValueError):
        main(["verify", *argv])
    evidence.unlink()
    with pytest.raises(ValueError):
        main(["verify", *argv])
    evidence.write_text("observed result\n")
    (tmp_path / "extra.txt").write_text("unmanifested")
    with pytest.raises(ValueError):
        main(["verify", *argv])


def test_manifest_rejects_external_link(tmp_path):
    (tmp_path / "outside.txt").symlink_to("/etc/os-release")
    with pytest.raises(ValueError):
        main(["create", "--stage-dir", str(tmp_path)])


def test_manifest_checksum_list_cannot_be_tampered(tmp_path):
    (tmp_path / "evidence.json").write_text(json.dumps({"status": "BLOCKED_TEST"}))
    main(["create", "--stage-dir", str(tmp_path)])
    (tmp_path / "SHA256SUMS").write_text("")
    with pytest.raises(ValueError):
        main(["verify", "--stage-dir", str(tmp_path)])
