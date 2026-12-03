"""Reproduce the model scan, classification check, and moving-pelvis trials."""
import argparse
import concurrent.futures
import hashlib
import json
import pathlib
import subprocess

HERE = pathlib.Path(__file__).resolve().parent
SCENARIOS = ("knee", "elbow", "shoulder", "torso", "knee_l", "elbow_l", "shoulder_l")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=pathlib.Path, default=HERE / "build/tune_rajagopal")
    parser.add_argument("--seed", type=int, default=982018)
    parser.add_argument("--samples", type=int, default=1000)
    parser.add_argument("--cycles", type=int, default=2)
    args = parser.parse_args()
    binary = args.binary.resolve()
    (HERE / "validation_summary.json").unlink(missing_ok=True)

    def run(*arguments):
        if arguments[0] == "simulate":
            (HERE / f"trajectory_{arguments[1]}_summary.json").unlink(missing_ok=True)
        result = subprocess.run([str(binary), *map(str, arguments)], cwd=HERE,
                                text=True, capture_output=True)
        print(result.stdout, end="", flush=True)
        if result.returncode:
            raise RuntimeError(f"{arguments}: {result.stderr}")

    run("scan")
    run("sweep")
    run("validate", args.seed, args.samples)
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        jobs = [pool.submit(run, "simulate", scenario, args.cycles) for scenario in SCENARIOS]
        # Observe every result, including failures in independent trials.
        failures = []
        for job in jobs:
            try:
                job.result()
            except Exception as error:
                failures.append(str(error))

    sources = ["Rajagopal2015.urdf", "RajagopalSingularity.h", "tune_rajagopal.cpp",
               "prepare_handler.py", "../../src/tasks/SingularityHandler.cpp",
               "../../src/tasks/SingularityHandler.h"]
    report = {
        "classification": json.loads((HERE / "classification_summary.json").read_text()),
        "trajectories": [json.loads((HERE / f"trajectory_{s}_summary.json").read_text())
                         if (HERE / f"trajectory_{s}_summary.json").exists()
                         else {"scenario": s, "passed": False} for s in SCENARIOS],
        "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
        "source_sha256": {name: hashlib.sha256((HERE / name).read_bytes()).hexdigest() for name in sources},
        "failures": failures,
    }
    (HERE / "validation_summary.json").write_text(json.dumps(report, indent=2) + "\n")
    if failures:
        raise SystemExit("\n".join(failures))
    print("All acceptance checks passed; see validation_summary.json.")


if __name__ == "__main__":
    main()
