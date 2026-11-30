"""Tests for scripts/check_forbidden_slots.sh: no source of the glim_localization packages names GLIM's covariance slot."""
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "check_forbidden_slots.sh"
SLOT = "request_to_compute_covariances"
PACKAGES = ["glim_localization", "glim_localization_ros2", "glim_localization_msgs"]


@pytest.fixture
def repo(tmp_path):
    for package in PACKAGES:
        (tmp_path / package / "src").mkdir(parents=True)
        (tmp_path / package / "src" / "a.cpp").write_text("int main() { return 0; }\n")
    return tmp_path


def run(repo, env=None):
    return subprocess.run(["bash", str(SCRIPT), str(repo)], capture_output=True, text=True, check=False, env=env)


def test_a_clean_tree_passes(repo):
    result = run(repo)
    assert result.returncode == 0, result.stderr
    assert "PASS" in result.stdout


def test_the_real_tree_passes():
    result = subprocess.run(["bash", str(SCRIPT)], capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize("package", PACKAGES)
def test_a_source_that_names_the_slot_fails_in_each_package(repo, package):
    path = repo / package / "src" / "a.cpp"
    path.write_text(f"// OdometryEstimationCallbacks::{SLOT}(x);\n")
    result = run(repo)
    assert result.returncode == 1
    assert str(path) in result.stderr
    assert "GLIM's covariance slot after an unload" in result.stderr


def test_a_nested_build_directory_is_scanned_too(repo):
    nested = repo / "glim_localization_ros2" / "build" / "x"
    nested.mkdir(parents=True)
    (nested / "gen.cpp").write_text(f"{SLOT}\n")
    result = run(repo)
    assert result.returncode == 1
    assert "build/x/gen.cpp" in result.stderr


@pytest.mark.parametrize("package", PACKAGES)
def test_a_missing_package_directory_fails(repo, package):
    (repo / package / "src" / "a.cpp").unlink()
    (repo / package / "src").rmdir()
    (repo / package).rmdir()
    result = run(repo)
    assert result.returncode == 1
    assert "is missing" in result.stderr


def test_a_grep_error_fails_instead_of_passing(repo, tmp_path_factory):
    bin_dir = tmp_path_factory.mktemp("bin")
    (bin_dir / "grep").write_text("#!/bin/bash\necho 'grep: boom' >&2\nexit 2\n")
    (bin_dir / "grep").chmod(0o755)
    import os

    env = {**os.environ, "PATH": f"{bin_dir}:{os.environ['PATH']}"}
    result = run(repo, env)
    assert result.returncode == 1
    assert "grep failed with status 2" in result.stderr
