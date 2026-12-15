"""Check the saved raw sweep collections, including every encoder and force trace."""
import hashlib
import json
from pathlib import Path
import tarfile


def observations(dataset):
    # Wall timestamps vary between acquisitions. Keep simulated time and check
    # every point's reference before replacing the randomly generated session ID.
    dataset.pop("timestamp")
    dataset["config"]["force_tuning"].pop("tuned_at")
    session, = dataset["spool_trace"]
    identifier = session.pop("session_id")
    for sweep in dataset["sweeps"]:
        for point in sweep["data_points"]:
            if point.pop("spool_trace_session") != identifier:
                raise ValueError("Point references another spool trace")
    return dataset


def main():
    directory = Path(__file__).parent
    evidence = json.loads((directory / "timings.json").read_text())
    reference = None
    with tarfile.open(directory / "sweeps.tar.xz") as archive:
        for batch in evidence["colab"]:
            for job in batch["jobs"]:
                name = job["experiment_id"]
                data = archive.extractfile(f"{name}/sweeps.json").read()
                if hashlib.sha256(data).hexdigest() != job["sweeps_sha256"]:
                    raise ValueError(f"{name} checksum mismatch")
                observed = observations(json.loads(data))
                if reference is None:
                    reference = observed
                elif observed != reference:
                    raise ValueError(f"{name} observations differ")
                print(name, sum(len(s["data_points"]) for s in observed["sweeps"]), "points")


if __name__ == "__main__":
    main()
