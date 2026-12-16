"""Offline coverage of the Advanced benchmark, including real trace analysis and charts."""

import csv
import gzip
import json
import signal
import subprocess
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from simulation import analyze_gazebo_trace as analyzer
from simulation import gazebo_benchmark_runner as bench


def sample_trace(*, east_offset=0.0):
    """Minimal Gazebo samples through a full circuit, with a stationary DLZ and rollout."""
    rows = []
    dlz = (58.672 + east_offset, 46.718)

    def sample(x, y, z, seq, mode=10):
        telemetry = {
            "GLOBAL_POSITION_INT": {},
            "HEARTBEAT": {"custom_mode": mode, "base_mode": 128},
            "MISSION_CURRENT": {"seq": seq},
            "EXTENDED_SYS_STATE": {"vtol_state": 4},
        }
        pose = dict(sim_time_s=float(len(rows)), x=x, y=y, z=z, roll=0, pitch=0, yaw=0.03)
        rows.append(dict(pose=pose, telemetry=telemetry))

    sample(0, 0, 0.13, 1)
    sample(5, 0, 0.13, 1)
    sample(20, 0, 1, 1)
    sample(130, 5, 10, 2)
    sample(160, 30, 15, 3)
    sample(160, 65, 15, 4)
    sample(100, 60, 8, 15)
    sample(*dlz, 6, 15, 19)
    sample(*dlz, 3, 15, 20)
    for _ in range(4):
        sample(*dlz, 0.13, 15, 20)
    sample(*dlz, 1, 16)
    sample(*dlz, 5, 16)
    sample(-40, 35, 12, 17)
    sample(-20, 3, 8, 18)
    sample(5, 0, 3, 19)
    sample(25, 0, 0.13, 19)
    for _ in range(6):
        sample(30, 0, 0.13, 19)
    return json.dumps(dict(trace=rows)).encode()


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def test_center_distance_and_wheel_margin_are_distinct_at_the_same_stop():
    centered = analyzer.analyze_flight(json.loads(sample_trace())).metrics
    outside = analyzer.analyze_flight(json.loads(sample_trace(east_offset=1.1))).metrics
    assert centered["dlz_ecart_centre_m"] == pytest.approx(0)
    assert centered["dlz_marge_roues_m"] > 1
    assert outside["dlz_ecart_centre_m"] == pytest.approx(1.1)
    assert outside["dlz_marge_roues_m"] == pytest.approx(centered["dlz_marge_roues_m"] - 1.1)
    assert outside["dlz_marge_roues_m"] < 0


def test_profiles_and_plan_are_isolated_from_the_parent_environment(monkeypatch):
    monkeypatch.setenv("GAZEBO_ADVANCED_PARAMETERS", "unrelated.parm")
    monkeypatch.setenv("GAZEBO_BENCHMARK_ROS_DOMAIN_ID", "89")
    args = bench.parse_args(["--all", "-n", "2", "--guidance", "pose"])
    assert len(args.profiles) == 4
    schedule = list(bench.plan(args.profiles, args.runs))
    assert schedule == [(key, 1) for key in args.profiles] + [(key, 2) for key in reversed(args.profiles)]
    for key in args.profiles:
        env = bench.flight_environment(args, key)
        assert env["GAZEBO_ADVANCED_CAMERA"] == "0"
        assert env["ROS_DOMAIN_ID"] == "89"
        assert Path(env["GAZEBO_ADVANCED_MISSION"]).is_file()
        if key == "reference":
            assert env["GAZEBO_ADVANCED_PARAMETERS"] == ""
        else:
            assert Path(env["GAZEBO_ADVANCED_PARAMETERS"]).name == f"gazebo_advanced_{key.replace('-', '_')}.parm"


@pytest.mark.parametrize(
    "args",
    [
        ["inconnu"],
        ["reference", "-n", "0"],
        ["reference", "-n", "-1"],
        ["reference", "reference"],
        ["--all", "reference"],
        ["--all", "--parameters", "x.parm"],
        ["--replay", "logs", "--guidance", "pose"],
    ],
)
def test_invalid_options_do_not_start_pytest(args):
    with pytest.raises(SystemExit) as error:
        bench.parse_args(args)
    assert error.value.code == 2


def test_menu_and_dry_run_never_require_sitl(monkeypatch, tmp_path, capsys):
    answers = iter(["1, 2", "3", "pose", "timeout"])
    monkeypatch.setattr("builtins.input", lambda prompt: next(answers))
    assert bench.main(["--interactive", "--dry-run", "--output", str(tmp_path)]) == 0
    text = capsys.readouterr().out
    assert "livraison-rapide #3" in text and "retour-compact #3" in text and "timeout" in text
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("script", ["benchmark_gazebo_missions.sh", "benchmark_livraison_rapide.sh"])
def test_benchmark_launchers_forward_options_from_another_directory(tmp_path, script):
    result = subprocess.run(
        ["bash", str(bench.SIMULATION / script), "reference", "-n", "1", "--dry-run"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "reference #1" in result.stdout and "livraison-rapide" not in result.stdout


def test_legacy_count_selects_livraison_rapide_and_keeps_parameter_override(tmp_path, monkeypatch):
    overlay = tmp_path / "my parameters.parm"
    overlay.write_text("# test")
    monkeypatch.setenv("GAZEBO_ADVANCED_PARAMETERS", str(overlay))
    result = subprocess.run(
        ["bash", str(bench.SIMULATION / "benchmark_livraison_rapide.sh"), "4", "--dry-run"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "my parameters.parm" in result.stdout
    assert result.stdout.count("livraison-rapide #") == 4


def test_keyboard_interrupt_is_forwarded_and_waits_for_pytest_cleanup(monkeypatch):
    popen = MagicMock()
    process = popen.return_value.__enter__.return_value
    process.wait.side_effect = [KeyboardInterrupt, 2]
    monkeypatch.setattr(bench.subprocess, "Popen", popen)
    with pytest.raises(KeyboardInterrupt):
        bench.run_pytest(["pytest"], {}, None)
    process.send_signal.assert_called_once_with(signal.SIGINT)
    assert process.wait.call_count == 2


def test_runner_passes_environment_and_retains_child_error_log(tmp_path):
    log = tmp_path / "pytest.log"
    command = [
        sys.executable,
        "-c",
        "import os, sys; print(os.environ['BENCHMARK_TEST'], file=sys.stderr); sys.exit(3)",
    ]
    with log.open("w") as stream:
        assert bench.run_pytest(command, {"BENCHMARK_TEST": "diagnostic"}, stream) == 3
    assert log.read_text().strip() == "diagnostic"


def test_single_profile_success_with_repeated_flights(tmp_path, monkeypatch):
    monkeypatch.setattr(bench, "preflight", lambda guidance: None)

    def fake_test(directory, env, deposit):
        assert env["GAZEBO_ADVANCED_CAMERA"] == "0" and deposit == "confirmed"
        traces = directory / "pytest" / "my-flight"
        traces.mkdir(parents=True)
        offset = 0.25 if directory.name == "essai-2" else 0.0
        (traces / "trace.json.gz").write_bytes(gzip.compress(sample_trace(east_offset=offset)))
        (directory / "pytest.xml").write_text("<testsuite><testcase/></testsuite>")
        (directory / "exit-code").write_text("0")

    monkeypatch.setattr(bench, "run_test", fake_test)
    assert bench.main(["vtol-bas", "-n", "2", "--guidance", "pose", "-o", str(tmp_path)]) == 0
    (campaign,) = tmp_path.iterdir()
    (profile,) = read_csv(campaign / "synthese.csv")
    assert profile["valides"] == profile["essais"] == "2"
    assert float(profile["temps_ecart_type_s"]) == 0
    assert float(profile["reussite_pct"]) == 100
    trials = read_csv(campaign / "essais.csv")
    assert [float(row["dlz_ecart_centre_m"]) for row in trials] == pytest.approx([0, 0.25])
    margins = [float(row["dlz_marge_roues_m"]) for row in trials]
    assert float(profile["ecart_dlz_moyen_m"]) == pytest.approx(0.125)
    assert float(profile["marge_roues_dlz_min_m"]) == min(margins)
    assert float(profile["marge_roues_dlz_moyenne_m"]) == pytest.approx(sum(margins) / 2)


@pytest.mark.parametrize(
    "payload", [b"not gzip", gzip.compress(b'{"trace": [')[:-4], gzip.compress(b'{"trace": [{}]}')]
)
def test_unreadable_compressed_trace_is_an_analysis_error(tmp_path, payload):
    path = tmp_path / "trace.json.gz"
    path.write_bytes(payload)
    with pytest.raises(ValueError):
        analyzer.analyze(path)


def test_replay_legacy_results_distinguishes_rejected_and_unmeasurable_runs(tmp_path):
    source = tmp_path / "livraison-rapide.abc123"
    for i, log in enumerate(("1 passed", "E    AssertionError: rollover\n1 failed"), 1):
        root = source / f"essai-{i}"
        nested = root / "pytest" / "arbitrary-pytest-directory"
        nested.mkdir(parents=True)
        (root / "pytest.log").write_text(log)
        (nested / "trace.json.gz").write_bytes(gzip.compress(sample_trace()) if i == 2 else b"bad data")

    trials = [bench.read_trial(*entry) for entry in bench.replay_plan(source)]
    assert [trial.category for trial in trials] == ["incomplet", "rejeté"]
    assert trials[0].analysis_error
    assert "rollover" in trials[1].reason
    assert trials[1].result is not None


def test_campaign_runs_every_trial_and_keeps_rejections_out_of_statistics(monkeypatch, tmp_path):
    monkeypatch.setattr(bench, "preflight", lambda guidance: None)
    attempts = []

    def fake_pytest(command, env, log):
        assert command[-1] == f"{bench.TEST}[timeout]"
        assert env["GAZEBO_ADVANCED_CAMERA"] == "1"
        directory = Path(log.name).parent
        attempts.append(directory.parent.name)
        trace_dir = directory / "pytest" / "test_with_a_different_name"
        trace_dir.mkdir(parents=True)
        index = len(attempts)
        tag = {1: '<failure message="bad heading"/>', 2: '<skipped message="not available"/>'}.get(index, "")
        (directory / "pytest.xml").write_text(f"<testsuite><testcase>{tag}</testcase></testsuite>")
        if index != 2:
            data = json.loads(sample_trace())
            for row in data["trace"]:
                row["pose"]["sim_time_s"] *= index
            (trace_dir / "trace.json").write_text(json.dumps(data))
        return 1 if index == 1 else 0

    monkeypatch.setattr(bench, "run_pytest", fake_pytest)
    result = bench.main(["livraison-rapide", "reference", "--runs", "2", "--deposit", "timeout", "-o", str(tmp_path)])
    assert result == 1
    assert attempts == ["livraison-rapide", "reference", "reference", "livraison-rapide"]
    (campaign,) = tmp_path.iterdir()
    assert bench.main(["--replay", str(campaign), "-o", str(tmp_path)]) == 1
    (output,) = tmp_path.glob("relecture.*")
    rows = read_csv(output / "essais.csv")
    assert [row["bilan"] for row in rows] == ["rejeté", "erreur", "validé", "validé"]
    summaries = read_csv(output / "synthese.csv")
    assert [row["valides"] for row in summaries] == ["1", "1"]
    assert float(summaries[0]["temps_median_s"]) == float(rows[3]["temps_s"])
    assert float(summaries[1]["ecart_mediane_vs_premier_s"]) < 0
    assert len(json.loads((output / "mesures.json").read_text())) == 3
    assert len(read_csv(output / "sections.csv")) == 3 * 12
    assert len(list(output.glob("trajectoire_*.csv"))) == 3
    assert (output / "synthese.csv").read_bytes() == (campaign / "synthese.csv").read_bytes()
    for name in ("comparatif.png", "synthese.png", "roulage.png"):
        assert (output / name).read_bytes().startswith(b"\x89PNG")


def test_missing_trace_cannot_be_counted_as_success(tmp_path):
    (tmp_path / "pytest.xml").write_text("<testsuite><testcase/></testsuite>")
    (tmp_path / "exit-code").write_text("0")
    trial = bench.read_trial("reference", 1, tmp_path)
    assert not trial.valid
    assert trial.category == "incomplet"
    assert "0 traces" in trial.analysis_error
    bench.write_report([trial], tmp_path)
    assert (tmp_path / "synthese.png").is_file()
    assert read_csv(tmp_path / "synthese.csv")[0]["temps_median_s"] == ""
    assert read_csv(tmp_path / "synthese.csv")[0]["marge_roues_dlz_min_m"] == ""


def test_duplicate_traces_and_failed_process_cannot_produce_a_false_success(tmp_path):
    (tmp_path / "pytest.xml").write_text("<testsuite><testcase/></testsuite>")
    (tmp_path / "exit-code").write_text("1")
    for name in ("one", "two"):
        directory = tmp_path / "pytest" / name
        directory.mkdir(parents=True)
        (directory / "trace.json").write_bytes(sample_trace())
    trial = bench.read_trial("reference", 1, tmp_path)
    assert not trial.valid
    assert trial.status == "erreur"
    assert "2 traces" in trial.analysis_error
