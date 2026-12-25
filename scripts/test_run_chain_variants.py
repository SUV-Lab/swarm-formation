"""Shell harness regression checks with a disposable workspace and no ROS."""
from pathlib import Path
import subprocess


SCRIPT = Path(__file__).resolve().with_name("run_chain_variants.sh")


def run_sweep(workspace, output, binary="/bin/true"):
    source = workspace / "src/mmp_path_planning/src/path_manager/test"
    source.mkdir(parents=True, exist_ok=True)
    (source / "chain_experiment_test.cpp").write_text(
        "".join(f'if (v == "case{i}")\n' for i in range(40))
    )
    return subprocess.run(
        ["bash", str(SCRIPT), str(workspace), str(output), binary],
        capture_output=True, text=True, timeout=30,
    )


def test_preserves_existing_files_and_previous_sweeps(tmp_path):
    output = tmp_path / "test results"
    output.mkdir()
    previous = output / "tally.txt"
    previous.write_text("keep")
    runs = []
    for binary, status in [("/bin/true", 0), ("/bin/false", 1)]:
        result = run_sweep(tmp_path, output.name, binary)
        assert result.returncode == status, result.stderr
        assert previous.read_text() == "keep"
        line = next(s for s in result.stdout.splitlines() if s.startswith("output: "))
        directory = Path(line[len("output: "):])
        assert directory.parent == output
        assert directory not in runs
        runs.append(directory)
    assert (runs[0] / "tally.txt").read_text().endswith("DONE 40/40\n")
    assert (runs[1] / "tally.txt").read_text().endswith("DONE 0/40\n")


def test_refuses_a_file_as_output_root(tmp_path):
    output = tmp_path / "existing"
    output.write_text("keep")
    result = run_sweep(tmp_path, output)
    assert result.returncode == 2
    assert output.read_text() == "keep"
