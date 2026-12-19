"""Lancer et comparer les circuits Paradise Advanced avec Gazebo et ArduPlane SITL."""

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from importlib.util import find_spec
from pathlib import Path
from xml.etree import ElementTree as ET

from simulation.analyze_gazebo_trace import analyze
from simulation.gazebo_benchmark_report import Trial, write_report

SIMULATION = Path(__file__).resolve().parent
ROOT = SIMULATION.parent
REPORTS = ROOT / "logs/paradise-advanced-chrono"
TEST = "tests/vtol/integration/test_gazebo_takeoff.py::test_gazebo_advanced_lands_at_dlz_and_returns_to_runway"


@dataclass(frozen=True)
class Profile:
    label: str
    mission: str
    parameters: str | None = None


PROFILES = {
    "livraison-rapide": Profile(
        "Livraison rapide", "paradise_advanced_livraison_rapide.waypoints", "gazebo_advanced_livraison_rapide.parm"
    ),
    "retour-compact": Profile(
        "Retour compact", "paradise_advanced_retour_compact.waypoints", "gazebo_advanced_retour_compact.parm"
    ),
    "vtol-bas": Profile(
        "Circuit VTOL bas", "paradise_advanced_circuit_compact_vtol_bas.waypoints", "gazebo_advanced_vtol_bas.parm"
    ),
    "reference": Profile("Référence", "paradise_advanced.waypoints"),
}


def list_profiles():
    for i, (key, profile) in enumerate(PROFILES.items(), 1):
        print(f"  {i}. {key:<18} {profile.label}")


def interactive(args):
    list_profiles()
    selected = input("Numéros des profils séparés par un espace, ou * pour tous [1] › ").strip() or "1"
    keys = list(PROFILES)
    if selected != "*":
        indices = selected.replace(",", " ").split()
        choices = {str(i): key for i, key in enumerate(keys, start=1)}
        if not indices or any(index not in choices for index in indices):
            raise ValueError("Numéro de profil invalide.")
        keys = [choices[index] for index in indices]
    runs = str(args.runs) if args.runs is not None else input("Nombre d’essais par profil [3] › ").strip() or "3"
    guidance = args.guidance or input("Guidage par camera ou pose [camera] › ").strip() or "camera"
    deposit = (
        args.deposit
        or input("Dépôt confirmé ou sans réponse, confirmed ou timeout [confirmed] › ").strip()
        or "confirmed"
    )
    return [*keys, "--runs", runs, "--guidance", guidance, "--deposit", deposit]


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__, prog="bash simulation/benchmark_gazebo_missions.sh")
    parser.add_argument("profiles", nargs="*", metavar="PROFIL", help="Un ou plusieurs profils dans l’ordre souhaité")
    parser.add_argument("--list", action="store_true", help="Afficher les profils disponibles")
    parser.add_argument("-i", "--interactive", action="store_true", help="Choisir les profils et les essais au clavier")
    parser.add_argument("--all", action="store_true", help="Comparer les quatre profils")
    parser.add_argument("-n", "--runs", type=int, help="Nombre d’essais par profil (3 par défaut)")
    parser.add_argument("--guidance", choices=["camera", "pose"], help="Caméra FArUco (par défaut) ou pose Gazebo")
    parser.add_argument(
        "--deposit", choices=["confirmed", "timeout"], help="Réponse de la charge (confirmed par défaut)"
    )
    parser.add_argument("--parameters", type=Path, help="Remplacer le complément .parm pour un seul profil")
    parser.add_argument("-o", "--output", type=Path, default=REPORTS, help="Dossier parent des rapports")
    parser.add_argument("--dry-run", action="store_true", help="Afficher le plan sans lancer les simulations")
    parser.add_argument("--replay", type=Path, help="Recalculer les rapports d’une campagne existante, sans Gazebo")
    args = parser.parse_args(argv)
    if args.list:
        list_profiles()
        parser.exit()
    if args.replay:
        if (
            args.profiles
            or args.all
            or args.interactive
            or args.parameters
            or args.dry_run
            or args.guidance
            or args.deposit
            or args.runs is not None
        ):
            parser.error("--replay lit uniquement une campagne existante.")
        return args
    if args.interactive or (not argv and sys.stdin.isatty()):
        if args.profiles or args.all:
            parser.error("Utiliser le menu ou nommer les profils directement.")
        try:
            args = parser.parse_args([*argv, *interactive(args)])
        except (EOFError, ValueError) as error:
            parser.error(str(error) or "Saisie interrompue.")
    if args.all and args.profiles:
        parser.error("Choisir --all ou une liste de profils.")
    if args.all:
        args.profiles = list(PROFILES)
    if not args.profiles:
        parser.error("Choisir au moins un profil. Utiliser --list pour les afficher.")
    if set(args.profiles) - PROFILES.keys() or len(set(args.profiles)) != len(args.profiles):
        parser.error(f"Profils inconnus ou répétés. Utiliser un nom parmi {', '.join(PROFILES)}.")
    args.runs = args.runs if args.runs is not None else 3
    args.guidance = args.guidance or "camera"
    args.deposit = args.deposit or "confirmed"
    if args.runs < 1:
        parser.error("Le nombre d’essais doit être positif.")
    if args.parameters and len(args.profiles) != 1:
        parser.error("--parameters s’applique à un seul profil.")
    return args


def flight_environment(args, key):
    profile = PROFILES[key]
    mission = SIMULATION / "missions" / profile.mission
    overlay = args.parameters or (SIMULATION / "config" / profile.parameters if profile.parameters else None)
    for path in (mission, overlay):
        if path and not path.is_file():
            raise ValueError(f"Fichier introuvable ({path})")
    return {
        "GAZEBO_SITL_TESTS": "1",
        "GAZEBO_ADVANCED_CAMERA": "1" if args.guidance == "camera" else "0",
        "GAZEBO_ADVANCED_MISSION": str(mission),
        # Clear a previous shell override, including for the reference flight.
        "GAZEBO_ADVANCED_PARAMETERS": str(overlay.resolve()) if overlay else "",
        "ROS_DOMAIN_ID": os.environ.get("GAZEBO_BENCHMARK_ROS_DOMAIN_ID", "74"),
    }


def preflight(guidance):
    modules = ["pytest", "gz", "pymavlink", "matplotlib"]
    commands = [
        "gz",
        str(Path(os.environ.get("ARDUPILOT_SITL_ROOT", "/home/dev/ardupilot")) / "build/sitl/bin/arduplane"),
    ]
    if guidance == "camera":
        modules += ["rclpy", "faruco_bridge"]
        commands.append("ros2")
    missing = [f"Python {name}" for name in modules if find_spec(name) is None]
    missing.extend(command for command in commands if not shutil.which(command))
    if missing:
        raise ValueError(f"Prérequis absents ({', '.join(missing)}). Lancer le banc dans le conteneur dev préparé.")


def plan(profiles, runs):
    # Interleave profiles and alternate the starting order for each round.
    for number in range(1, runs + 1):
        for key in profiles if number % 2 else reversed(profiles):
            yield key, number


def run_pytest(command, env, log):
    # The fixture owns Gazebo and SITL in separate process groups. Give pytest
    # time to write the trace and shut them down when the user presses Ctrl+C.
    started = time.monotonic()
    with subprocess.Popen(
        command, env={**os.environ, **env}, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
    ) as process:
        try:
            while True:
                try:
                    return process.wait(timeout=60)
                except subprocess.TimeoutExpired:
                    elapsed = round(time.monotonic() - started)
                    print(f"  Simulation en cours · {elapsed} s écoulées au chronomètre réel", flush=True)
        except KeyboardInterrupt:
            process.send_signal(signal.SIGINT)
            process.wait()
            raise


def run_test(directory, env, deposit):
    directory.mkdir(parents=True)
    command = [
        sys.executable,
        "-m",
        "pytest",
        "-q",
        "--tb=short",
        "--show-capture=no",
        "-p",
        "no:cacheprovider",
        f"--basetemp={directory / 'pytest'}",
        f"--junitxml={directory / 'pytest.xml'}",
        f"{TEST}[{deposit}]",
    ]
    with (directory / "pytest.log").open("w") as log:
        code = run_pytest(command, env, log)
    (directory / "exit-code").write_text(str(code))
    if code in (-signal.SIGINT, 130):
        raise KeyboardInterrupt


def verdict(directory):
    xml = directory / "pytest.xml"
    if not xml.exists():
        # Reports produced by the original livraison-rapide shell script.
        log = directory / "pytest.log"
        if log.is_file() and not (directory / "exit-code").exists():
            lines = log.read_text(errors="replace").splitlines()
            if lines and lines[-1].startswith("1 passed"):
                return "validé", ""
            if lines and lines[-1].startswith("1 failed"):
                return "rejeté", next((line[1:].strip() for line in lines if line.startswith("E ")), "Test en échec")
        return "erreur", "Rapport pytest absent, voir pytest.log"
    try:
        cases = ET.parse(xml).findall(".//testcase")
        if len(cases) != 1:
            return "erreur", f"{len(cases)} tests trouvés, un seul attendu"
        case = cases[0]
        for tag in ("error", "skipped", "failure"):
            problem = case.find(tag)
            if problem is not None:
                message = problem.get("message") or tag
                return ("rejeté" if tag == "failure" else "erreur"), message.splitlines()[0]
        code = (directory / "exit-code").read_text().strip()
        return ("validé", "") if code == "0" else ("erreur", f"pytest a terminé avec le code {code}")
    except (OSError, ET.ParseError) as error:
        return "erreur", f"Résultat pytest illisible ({error})"


def read_trial(key, number, directory):
    status, reason = verdict(directory)
    trial = Trial(PROFILES[key].label, number, status, reason, directory)
    traces = list((directory / "pytest").rglob("trace.json"))
    traces.extend((directory / "pytest").rglob("trace.json.gz"))
    if len(traces) != 1:
        trial.analysis_error = f"{len(traces)} traces trouvées, une seule attendue"
    else:
        trial.trace = traces[0]
        try:
            trial.result = analyze(trial.trace)
        except ValueError as error:
            trial.analysis_error = str(error)
    return trial


def replay_plan(source):
    manifest = source / "campagne.json"
    if manifest.is_file():
        data = json.loads(manifest.read_text())
        if not isinstance(data, dict):
            raise ValueError("Fichier campagne.json invalide.")
        profiles, runs = data.get("profiles"), data.get("runs")
        if (
            not isinstance(profiles, list)
            or not profiles
            or not all(isinstance(key, str) and key in PROFILES for key in profiles)
        ):
            raise ValueError("Profils de campagne invalides.")
        if type(runs) is not int or runs < 1 or len(profiles) != len(set(profiles)):
            raise ValueError("Nombre d’essais invalide ou profil répété.")
        return [(key, number, source / key / f"essai-{number}") for key, number in plan(profiles, runs)]
    # Initial versions had one directory per run, directly below the campaign.
    legacy = sorted(
        (int(path.name[6:]), path) for path in source.glob("essai-*") if path.is_dir() and path.name[6:].isdigit()
    )
    if not legacy or not source.name.startswith("livraison-rapide."):
        raise ValueError(f"Aucune campagne reconnue dans {source}")
    return [("livraison-rapide", number, path) for number, path in legacy]


def benchmark(args):
    if args.replay:
        schedule = replay_plan(args.replay.resolve())
        prefix = "relecture"
    else:
        environments = {key: flight_environment(args, key) for key in args.profiles}
        print(f"{args.runs} essai(s) par profil · guidage {args.guidance} · dépôt {args.deposit}")
        for key, env in environments.items():
            overlay = Path(env["GAZEBO_ADVANCED_PARAMETERS"]).name or "paramètres de base"
            print(f"  {key} · {PROFILES[key].mission} · {overlay}")
        if args.dry_run:
            print("Ordre des vols", " → ".join(f"{key} #{i}" for key, i in plan(args.profiles, args.runs)))
            return 0
        preflight(args.guidance)
        prefix = args.profiles[0] if len(args.profiles) == 1 else "comparaison"

    args.output.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix=f"{prefix}.", dir=args.output.resolve()))
    if not args.replay:
        metadata = dict(
            profiles=args.profiles,
            runs=args.runs,
            guidance=args.guidance,
            deposit=args.deposit,
            environments=environments,
        )
        (output / "campagne.json").write_text(json.dumps(metadata, indent=2) + "\n")
        schedule = [(key, n, output / key / f"essai-{n}") for key, n in plan(args.profiles, args.runs)]
    print(f"Rapports dans {output}", flush=True)
    trials = []
    try:
        for i, (key, number, directory) in enumerate(schedule, start=1):
            print(f"\n[{i}/{len(schedule)}] {PROFILES[key].label} · essai {number}", flush=True)
            try:
                if not args.replay:
                    run_test(directory, environments[key], args.deposit)
                trial = read_trial(key, number, directory)
            except OSError as error:
                trial = Trial(PROFILES[key].label, number, "erreur", str(error), directory)
            trials.append(trial)
            duration = f" · {trial.metrics['temps_s']:.2f} s" if trial.result else ""
            print(f"{trial.category}{duration}", flush=True)
            for problem in (trial.reason, trial.analysis_error):
                if problem:
                    print(f"  {problem}", flush=True)
    finally:
        if trials:
            write_report(trials, output)
    print(f"Rapports dans {output}")
    return 0 if all(trial.valid for trial in trials) else 1


def main(argv=None):
    try:
        return benchmark(parse_args(sys.argv[1:] if argv is None else argv))
    except (OSError, ValueError, KeyError, ImportError) as error:
        print(f"Benchmark impossible. {error}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("Benchmark interrompu.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
