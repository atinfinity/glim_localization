"""Checks that docker/Dockerfile.jetson stays a copy of docker/Dockerfile plus the Jetson changes.

The image is built on the board, not in CI, so these tests (and `docker build --check`) are what keeps
its pins honest.
"""
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def script_env(**extra):
    """The environment for a check script: the image's own GLIM_LOC_* settings (CUDA, a gtsam_points source build,
    the Dockerfile name) are dropped, so a test sees only what it sets, in any image. GLIM_LOC_PYTHON stays."""
    base = {k: v for k, v in os.environ.items() if not k.startswith("GLIM_LOC_") or k == "GLIM_LOC_PYTHON"}
    return {**base, **extra}
CPU = (ROOT / "docker" / "Dockerfile").read_text()
CUDA = (ROOT / "docker" / "Dockerfile.cuda").read_text()
JETSON = (ROOT / "docker" / "Dockerfile.jetson").read_text()

# Pins that the images and scripts/check_deps.sh share.
SHARED_ARGS = (
    "GLIM_COMMIT", "GTSAM_VERSION", "GTSAM_POINTS_VERSION", "KOIDE3_PPA_KEY_FPR", "GLIM_ROS2_COMMIT",
    "GTSAM_SHA256_AMD64", "GTSAM_SHA256_ARM64", "GTSAM_POINTS_SHA256_AMD64", "GTSAM_POINTS_SHA256_ARM64",
)


def args(text):
    return dict(re.findall(r"^ARG (\w+)=(\S+)$", text, re.M))


def instructions(text):
    """Non-comment, non-blank lines, with surrounding whitespace removed."""
    return [line.strip() for line in text.splitlines() if line.strip() and not line.lstrip().startswith("#")]


def test_shared_pins_are_equal():
    cpu, jetson = args(CPU), args(JETSON)
    check_deps = (ROOT / "scripts" / "check_deps.sh").read_text()
    for name in SHARED_ARGS:
        assert jetson.get(name) == cpu[name], name
        pinned = re.search(rf"^{name}=(\S+)$", check_deps, re.M)
        if pinned:
            assert pinned.group(1) == cpu[name], name


def test_all_images_pin_the_same_base_by_digest():
    sim = (ROOT / "docker" / "sim" / "Dockerfile").read_text()
    bases = [re.findall(r"^FROM (\S+)", text, re.M) for text in (CPU, CUDA, JETSON, sim)]
    assert bases[0] == bases[1] == bases[2] == bases[3], bases
    assert len(bases[0]) == 1 and re.fullmatch(r"ros:jazzy-ros-base@sha256:[0-9a-f]{64}", bases[0][0]), bases


def test_cpu_lines_appear_in_order_in_the_jetson_dockerfile():
    # Every line of the CPU Dockerfile, except the ones the Jetson variant replaces and the image inputs
    # manifest, must appear in the same order in the Jetson one (a subset check by design).
    cpu = CPU.split("\n# Lets scripts/ci_local.sh check", 1)[0]
    replaced = [
        "RUN apt-get update \\",  # Only the first RUN: it gains an architecture check before it.
        "amd64 | arm64) ;; \\",  # The architecture check admits arm64 only.
        # gtsam_points is built from source in its own layer: no deb is downloaded or installed.
        '&& (cd "${debs}" && apt-get download "libgtsam-notbb-dev=${GTSAM_VERSION}" '
        '"libgtsam-points-dev=${GTSAM_POINTS_VERSION}") \\',
        '&& check_sha256 "libgtsam-points-dev_${GTSAM_POINTS_VERSION}" "GTSAM_POINTS_SHA256_${arch^^}" \\',
        '"${debs}/libgtsam-points-dev_${GTSAM_POINTS_VERSION}_${arch}.deb" \\',
        "-DBUILD_WITH_CUDA=OFF -DBUILD_WITH_VIEWER=OFF \\",
        "-DBUILD_WITH_CUDA=OFF -DBUILD_WITH_VIEWER=OFF -DBUILD_WITH_CV_BRIDGE=OFF \\",
    ]
    jetson_lines = iter(instructions(JETSON))
    for line in instructions(cpu):
        if line in replaced:
            replaced.remove(line)
            continue
        assert any(line == other for other in jetson_lines), f"missing or out of order in Dockerfile.jetson: {line}"
    assert not replaced, f"replaced lines not found in docker/Dockerfile: {replaced}"


def test_jetson_dockerfile_is_arm64_only():
    assert 'if [ "$(dpkg --print-architecture)" != arm64 ]; then' in JETSON
    assert "docker/Dockerfile.jetson supports arm64 only" in JETSON
    assert "amd64)" not in JETSON and "amd64 |" not in JETSON
    assert "x86_64" not in JETSON
    assert "         arm64) ;; \\" in JETSON


def test_jetson_dockerfile_builds_with_cuda_for_orin_only():
    assert "BUILD_WITH_CUDA=OFF" not in JETSON
    # gtsam_points, GLIM and glim_ros2.
    assert JETSON.count("-DBUILD_WITH_CUDA=ON") == 3
    assert JETSON.count('"-DCMAKE_CUDA_ARCHITECTURES=${CUDA_ARCHITECTURES}"') == 3
    assert args(JETSON)["CUDA_ARCHITECTURES"] == "87"
    # CPU options of gtsam_points as in the PPA build: OpenMP on (its default), TBB and -march=native off.
    assert "-DBUILD_WITH_MARCH_NATIVE=OFF -DBUILD_WITH_TBB=OFF" in JETSON
    assert "BUILD_WITH_TBB=ON" not in JETSON and "BUILD_WITH_OPENMP=OFF" not in JETSON
    assert "native" not in "\n".join(instructions(JETSON)).replace("MARCH_NATIVE", "")
    assert "-DBUILD_WITH_MARCH_NATIVE=OFF" in JETSON
    for name in ("GLIM_LOC_BUILD_WITH_CUDA=ON", "GLIM_LOC_CUDA_VERSION=${CUDA_VERSION}",
                 "GLIM_LOC_GTSAM_POINTS_FROM_SOURCE=1", "GLIM_LOC_IMAGE_DOCKERFILE=docker/Dockerfile.jetson"):
        assert name in JETSON, name
    # The GPU comes from the runtime, never from a variable baked into the image.
    assert not re.search(r"^\s*(ENV\s+)?NVIDIA_VISIBLE_DEVICES=", JETSON, re.M)
    assert "NVIDIA_DRIVER_CAPABILITIES=compute,utility" in JETSON


def test_jetson_cuda_packages_and_repository_are_pinned():
    jetson = args(JETSON)
    assert jetson["CUDA_REPO"] == "https://repo.download.nvidia.com/jetson/common"
    assert jetson["CUDA_REPO_SUITE"] == "r39.2"
    assert jetson["CUDA_VERSION"] == "13.2" and jetson["CUDA_PKG_SUFFIX"] == "13-2"
    for name in ("CUDA_NVCC_VERSION", "CUDA_CUDART_VERSION", "CUDA_CCCL_VERSION"):
        assert jetson[name] == "13.2.86-1", name
    for package in ("cuda-nvcc", "cuda-cudart-dev", "cuda-cccl"):
        assert f'"{package}-${{CUDA_PKG_SUFFIX}}=' in JETSON, package
    # The headers of the gtsam_points source build, pinned too.
    pins = {"libcurand-dev": ("CUDA_CURAND_DEV_VERSION", "10.4.2.66-1"),
            "libcusolver-dev": ("CUDA_CUSOLVER_DEV_VERSION", "12.2.0.11-1"),
            "libcusparse-dev": ("CUDA_CUSPARSE_DEV_VERSION", "12.7.10.12-1")}
    for package, (name, version) in pins.items():
        assert jetson[name] == version, name
        assert f'"{package}-${{CUDA_PKG_SUFFIX}}=${{{name}}}"' in JETSON, package
    # Only these six, no metapackage, no cuBLAS and no cuDNN.
    assert len(re.findall(r'^\s+"cuda-\w', JETSON, re.M)) == 3 and len(re.findall(r'^\s+"libcu\w', JETSON, re.M)) == 3
    assert "cuda-toolkit" not in JETSON and "cudnn" not in JETSON and "cublas" not in JETSON
    # The key file holds one primary key (with two subkeys): the primary fingerprint is pinned, as for the PPA.
    assert re.fullmatch(r"[0-9A-F]{40}", jetson["CUDA_REPO_KEY_FPR"]), jetson["CUDA_REPO_KEY_FPR"]
    assert jetson["CUDA_REPO_KEY_FPR"] == "3C6D1FF3100C8C3ABB0869C0E6543461A9996195"
    assert "CUDA_REPO_KEY_FPRS" not in JETSON
    assert 'if [ "${fprs}" != "${CUDA_REPO_KEY_FPR}" ]' in JETSON
    # Only the pinned key (and its subkeys) is exported into the apt keyring.
    assert 'gpg --batch --export "${CUDA_REPO_KEY_FPR}" > /etc/apt/keyrings/cuda_repo.gpg' in JETSON
    assert "[signed-by=/etc/apt/keyrings/cuda_repo.gpg] ${CUDA_REPO} ${CUDA_REPO_SUITE} main" in JETSON
    assert 'if [ "${fprs}" != "${KOIDE3_PPA_KEY_FPR}" ]' in JETSON


def test_gtsam_points_is_built_from_source_at_the_tagged_commit():
    commit = args(JETSON)["GTSAM_POINTS_COMMIT"]
    assert re.fullmatch(r"[0-9a-f]{40}", commit), commit
    # The commit of the tag v1.2.2, which the PPA debs and docs/DEPENDENCIES.md name.
    assert commit == "9d32e7dbecf6015560d84b4901d6b0a6f483ec46"
    assert "9d32e7d" in (ROOT / "docs" / "DEPENDENCIES.md").read_text()
    assert 'git checkout --detach "${GTSAM_POINTS_COMMIT}"' in JETSON
    assert 'test "$(git rev-parse HEAD)" = "${GTSAM_POINTS_COMMIT}"' in JETSON
    # GTSAM comes as the PPA deb (checked by SHA256); no gtsam_points deb of any kind is installed.
    assert "libgtsam-points" not in "\n".join(instructions(JETSON))
    assert '"libgtsam-notbb-dev=${GTSAM_VERSION}"' in JETSON
    assert 'check_sha256 "libgtsam-notbb-dev_${GTSAM_VERSION}" "GTSAM_SHA256_${arch^^}"' in JETSON


def test_cuda_dockerfile_is_unchanged_by_the_jetson_variant():
    assert "Dockerfile.jetson" not in CUDA and "Dockerfile.jetson" not in CPU


def test_jetson_image_inputs_match_the_dockerfile_copies():
    script = (ROOT / "scripts" / "check_cuda_image_inputs.sh").read_text()
    listed = re.search(r"^cuda_image_inputs=\((.*?)^\)", script, re.M | re.S).group(1).split()
    copies = re.findall(r"^COPY (\S+?)/? /etc/glim_localization/inputs/(\S+?)/?$", JETSON, re.M)
    assert copies, "Dockerfile.jetson has no inputs manifest"
    assert all(src == dst for src, dst in copies), copies
    # The same list as the script, with this Dockerfile in place of docker/Dockerfile.cuda.
    expected = ["docker/Dockerfile.jetson" if path == "docker/Dockerfile.cuda" else path for path in listed]
    assert sorted(src for src, _ in copies) == sorted(expected)
    assert all((ROOT / src).exists() for src, _ in copies)


# --- Running the Jetson image: compose service, docker_run.sh, check_deps.sh, check_cuda_image_inputs.sh ---

SCRIPTS = ROOT / "scripts"


def jetson_service():
    compose = (ROOT / "docker" / "compose.yaml").read_text()
    return re.search(r"^  dev-jetson:\n(.*?)(?=^\S|^  \S)", compose, re.M | re.S).group(1)


def test_compose_service_uses_the_nvidia_runtime_not_cdi():
    service = jetson_service()
    assert "profiles: [jetson]" in service
    assert "image: ${GLIM_LOC_JETSON_IMAGE:-glim_localization:dev-jetson}" in service
    assert "platform: linux/arm64" in service
    assert "\n      - GLIM_LOC_REQUIRE_GPU  #" in service  # passed through, as in dev-cuda
    assert "dockerfile: docker/Dockerfile.jetson" in service
    assert re.search(r"^    runtime: nvidia$", service, re.M)
    assert "- NVIDIA_VISIBLE_DEVICES=all" in service
    assert "- NVIDIA_DRIVER_CAPABILITIES=compute,utility" in service
    assert "- build-jetson:/ws/build" in service
    assert "nvidia.com/gpu" not in service and "devices:" not in service.replace("NVIDIA_VISIBLE_DEVICES", "")
    assert re.search(r"^  build-jetson:$", (ROOT / "docker" / "compose.yaml").read_text(), re.M)


def test_compose_cpu_and_cuda_services_do_not_use_the_jetson_settings():
    compose = (ROOT / "docker" / "compose.yaml").read_text()
    others = compose.replace(jetson_service(), "")
    assert "runtime: nvidia" not in others and "NVIDIA_VISIBLE_DEVICES" not in others


def fake_docker(tmp_path, existing_images=()):
    """A docker stub: `image inspect` succeeds for existing_images, `compose ...` prints its arguments."""
    stub = tmp_path / "bin" / "docker"
    stub.parent.mkdir()
    stub.write_text(
        '#!/bin/bash\n'
        'if [[ "$1" == image ]]; then\n'
        f'  case "$3" in {"|".join(existing_images) or "NONE"}) exit 0;; *) exit 1;; esac\n'
        'fi\n'
        'echo "docker $*"\n')
    stub.chmod(0o755)
    return {**os.environ, "PATH": f"{stub.parent}:{os.environ['PATH']}"}


def run_docker_run(tmp_path, *argv, existing_images=(), **env):
    full = fake_docker(tmp_path, existing_images)
    for name in ("GLIM_LOC_IMAGE", "GLIM_LOC_CUDA_IMAGE", "GLIM_LOC_JETSON_IMAGE"):
        full.pop(name, None)
    full.update(env)
    return subprocess.run([str(SCRIPTS / "docker_run.sh"), *argv], capture_output=True, text=True, env=full)


def test_docker_run_jetson_selects_the_service(tmp_path):
    result = run_docker_run(tmp_path, "--jetson", "scripts/check_deps.sh")
    assert result.returncode == 0, result.stderr
    assert re.search(r"run --rm .*dev-jetson scripts/check_deps\.sh$", result.stdout.strip())
    assert "-f" in result.stdout and "--profile" not in result.stdout  # `run` needs no --profile for a named service


def test_docker_run_jetson_refuses_to_build_a_missing_image(tmp_path):
    result = run_docker_run(tmp_path, "--jetson", "true", GLIM_LOC_JETSON_IMAGE="loc-jetson")
    assert result.returncode == 1
    assert "loc-jetson (GLIM_LOC_JETSON_IMAGE) does not exist" in result.stderr
    (tmp_path / "ok").mkdir()
    ok = run_docker_run(tmp_path / "ok", "--jetson", "true", existing_images=["loc-jetson"], GLIM_LOC_JETSON_IMAGE="loc-jetson")
    assert ok.returncode == 0 and "dev-jetson" in ok.stdout


def test_docker_run_jetson_ignores_the_other_image_variables(tmp_path):
    result = run_docker_run(tmp_path, "--jetson", "true", GLIM_LOC_IMAGE="cpu", GLIM_LOC_CUDA_IMAGE="cuda")
    assert result.returncode == 0, result.stderr


def run_check_deps(tmp_path, installed, **env):
    """check_deps.sh with a dpkg-query stub that reports `installed` (package -> version) as installed."""
    stub = tmp_path / "bin" / "dpkg-query"
    stub.parent.mkdir()
    cases = "".join(f'  {name}) if [[ "$2" == *Version* ]]; then printf %s {version}; else printf "ii "; fi;;\n'
                    for name, version in installed.items())
    stub.write_text('#!/bin/bash\nname="${@: -1}"\ncase "$name" in\n' + cases + '  *) exit 1;;\nesac\n')
    stub.chmod(0o755)
    return subprocess.run(
        [str(SCRIPTS / "check_deps.sh")], capture_output=True, text=True,
        env=script_env(PATH=f"{stub.parent}:{os.environ['PATH']}", **env))


def test_check_deps_source_build_rejects_a_gtsam_points_deb(tmp_path):
    env = {"GLIM_LOC_BUILD_WITH_CUDA": "ON", "GLIM_LOC_GTSAM_POINTS_FROM_SOURCE": "1"}
    for package in ("libgtsam-points-dev", "libgtsam-points-cuda13.1-dev"):
        (tmp_path / package).mkdir()
        result = run_check_deps(tmp_path / package, {"libgtsam-notbb-dev": "4.3.0", package: "1.2.2"}, **env)
        assert result.returncode == 1
        assert f"{package} is installed next to the source build" in result.stderr


def test_check_deps_source_build_needs_cuda_mode(tmp_path):
    result = run_check_deps(tmp_path, {"libgtsam-notbb-dev": "4.3.0"}, GLIM_LOC_BUILD_WITH_CUDA="OFF",
                            GLIM_LOC_GTSAM_POINTS_FROM_SOURCE="1")
    assert result.returncode == 1 and "needs GLIM_LOC_BUILD_WITH_CUDA=ON" in result.stderr


def test_check_deps_source_build_needs_the_libraries(tmp_path):
    if (Path("/usr/local/lib/libgtsam_points.so")).exists():
        pytest.skip("a host with gtsam_points installed cannot show the failure")
    result = run_check_deps(tmp_path, {"libgtsam-notbb-dev": "4.3.0"}, GLIM_LOC_BUILD_WITH_CUDA="ON",
                            GLIM_LOC_GTSAM_POINTS_FROM_SOURCE="1")
    assert result.returncode == 1 and "/usr/local/lib/libgtsam_points.so is missing" in result.stderr


def test_check_deps_default_still_requires_the_ppa_package(tmp_path):
    # Without the source marker the deb is checked as before: CPU checks the version of libgtsam-points-dev ...
    result = run_check_deps(tmp_path, {"libgtsam-notbb-dev": "4.3.0", "libgtsam-points-dev": "0.0"})
    assert result.returncode == 1 and "libgtsam-points-dev is 0.0, expected 1.2.2" in result.stderr
    # ... and the CUDA image has the 13.1 build next to no CPU one.
    cuda = tmp_path / "cuda"
    cuda.mkdir()
    result = run_check_deps(cuda, {"libgtsam-notbb-dev": "4.3.0", "libgtsam-points-cuda13.1-dev": "1.2.2",
                                   "libgtsam-points-dev": "1.2.2"}, GLIM_LOC_BUILD_WITH_CUDA="ON")
    assert result.returncode == 1
    assert "libgtsam-points-dev is installed next to libgtsam-points-cuda13.1-dev" in result.stderr


def test_check_deps_cuda_version_comes_from_the_environment():
    script = (SCRIPTS / "check_deps.sh").read_text()
    assert 'CUDA_VERSION="${GLIM_LOC_CUDA_VERSION:-13.1}"' in script
    assert re.search(r"^ENV .*GLIM_LOC_CUDA_VERSION=\$\{CUDA_VERSION\}", JETSON.replace("\\\n", ""), re.M | re.S) \
        or "GLIM_LOC_CUDA_VERSION=${CUDA_VERSION}" in JETSON
    assert re.search(r"^ARG CUDA_VERSION=13\.2$", JETSON, re.M)


def populate_inputs(root, dockerfile):
    listed = re.search(r"^cuda_image_inputs=\((.*?)^\)", (SCRIPTS / "check_cuda_image_inputs.sh").read_text(),
                       re.M | re.S).group(1).split()
    for path in [dockerfile if p == "docker/Dockerfile.cuda" else p for p in listed]:
        source = ROOT / path
        if source.is_dir():
            shutil.copytree(source, root / path)
        else:
            (root / path).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(source, root / path)


def run_inputs_check(inputs_dir, **env):
    return subprocess.run([str(SCRIPTS / "check_cuda_image_inputs.sh")], capture_output=True, text=True,
                          env=script_env(GLIM_LOC_IMAGE_INPUTS_DIR=str(inputs_dir), **env))


def test_check_inputs_uses_the_dockerfile_from_the_environment(tmp_path):
    image = tmp_path / "jetson"
    populate_inputs(image, "docker/Dockerfile.jetson")
    jetson = {"GLIM_LOC_IMAGE_DOCKERFILE": "docker/Dockerfile.jetson"}
    assert run_inputs_check(image, **jetson).returncode == 0
    # Without the variable the script expects the CUDA Dockerfile, which this copy lacks.
    assert run_inputs_check(image).returncode == 1
    (image / "docker" / "Dockerfile.jetson").write_text("stale\n")
    stale = run_inputs_check(image, **jetson)
    assert stale.returncode == 1 and "./docker/Dockerfile.jetson" in stale.stderr
    assert "--profile jetson build dev-jetson" in stale.stderr and "build dev-cuda" not in stale.stderr


def test_check_inputs_default_hint_still_names_dev_cuda(tmp_path):
    image = tmp_path / "cuda"
    populate_inputs(image, "docker/Dockerfile.cuda")
    assert run_inputs_check(image).returncode == 0
    (image / "docker" / "Dockerfile.cuda").write_text("stale\n")
    stale = run_inputs_check(image)
    assert stale.returncode == 1
    assert "build dev-cuda" in stale.stderr and "dev-jetson" not in stale.stderr
