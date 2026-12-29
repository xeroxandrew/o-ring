"""Define the CPU-only Modal worker. Constructing the app does not launch a job."""

from pathlib import Path

import modal


SOURCES = (
    "CMakeLists.txt",
    "models/fixtures/reference.xml",
    "src/simulation/reference.cpp",
    "tests/reference.cmake",
    "cloud/__init__.py",
    "cloud/artifacts.py",
    "cloud/report.py",
)


def reference_job(volume_name: str):
    version = "4.2.0"
    digest = "dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152"
    url = (
        "https://github.com/google-deepmind/mujoco/releases/download/"
        f"{version}/mujoco-{version}-linux-x86_64.tar.gz"
    )
    image = (
        modal.Image.debian_slim(python_version="3.12")
        .apt_install("ca-certificates", "curl", "cmake", "g++", "make")
        .run_commands(
            'test "$(uname -m)" = x86_64',
            f"curl -fsSL --proto '=https' --max-time 120 '{url}' -o /tmp/mujoco.tar.gz",
            f"echo '{digest}  /tmp/mujoco.tar.gz' | sha256sum --check -",
            "mkdir /opt/mujoco && tar -xzf /tmp/mujoco.tar.gz -C /opt/mujoco --strip-components=1"
            " && test -f /opt/mujoco/include/mujoco/mujoco.h && rm /tmp/mujoco.tar.gz",
        )
    )
    project = Path(__file__).resolve().parents[1]
    for source in SOURCES:
        path = project / source
        if not path.is_file() or path.resolve() != path or path.stat().st_nlink != 1:
            raise ValueError("Missing or linked worker source")
        image = image.add_local_file(path, f"/root/{source}")

    app = modal.App("oring-reference", include_source=False)
    volume = modal.Volume.from_name(volume_name, create_if_missing=True)

    @app.function(
        image=image,
        volumes={"/artifacts": volume},
        serialized=True,
        include_source=False,
        name="reference",
        cpu=(2, 2),
        memory=(8192, 8192),
        max_containers=1,
        startup_timeout=120,
        timeout=300,
        retries=0,
        scaledown_window=2,
    )
    def reference(artifact_id: str, commit: str) -> dict:
        import json
        import re
        import shutil
        import subprocess
        import tempfile
        from pathlib import Path

        stage = "inputs"
        try:
            from cloud.artifacts import register, verify
            from cloud.report import render_report

            if not re.fullmatch(r"art_[0-9a-f]{32}", artifact_id) or not re.fullmatch(
                r"[0-9a-f]{40}", commit
            ):
                raise ValueError

            def execute(*args):
                return subprocess.run(
                    args, cwd="/root", check=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT
                ).stdout

            def prepare(root):
                nonlocal stage
                run = root / artifact_id
                build = root / "build"
                stage = "build"
                execute("cmake", "-S", ".", "-B", build, "-DCMAKE_BUILD_TYPE=Release",
                        "-DMUJOCO_ROOT=/opt/mujoco")
                execute("cmake", "--build", build, "--parallel", "2")
                stage = "ctest"
                log = execute("ctest", "--test-dir", build, "--no-tests=error", "--output-on-failure")
                stage = "simulation"
                run.mkdir(exist_ok=False)
                (run / "ctest.log").write_bytes(log)
                execute(Path(build) / "oring_reference", "--output-dir", run)

                stage = "report"
                summary = json.loads((run / "summary.json").read_text(encoding="utf-8"))
                if summary["mujoco_version"] != version or summary["passed"] is not True:
                    raise ValueError
                render_report(run)
                stage = "verification"
                config = {
                    "model": "models/fixtures/reference.xml",
                    "mujoco_version": version,
                    "mujoco_archive_sha256": digest,
                    "steps": summary["steps"],
                    "timestep_s": summary["timestep_s"],
                    "build_type": "Release",
                    "location": {"provider": "modal", "volume": volume_name, "directory": artifact_id},
                }
                public_record = register(root, artifact_id, commit, config)
                if verify(root, artifact_id) != public_record:
                    raise ValueError
                return public_record

            # Seal on the worker's native filesystem before crossing the mount.
            # Never expose a completion marker until all four files are closed.
            with tempfile.TemporaryDirectory() as work:
                root = Path(work)
                public_record = prepare(root)
                stage = "persistence"
                destination = Path("/artifacts") / artifact_id
                destination.mkdir(exist_ok=False)
                for name in ("ctest.log", "trajectory.csv", "summary.json", "report.html", "private.json"):
                    shutil.copyfile(root / artifact_id / name, destination / name)
                volume.commit()
                return public_record
        except Exception:
            raise RuntimeError(f"reference stage: {stage}") from None

    return app, reference
