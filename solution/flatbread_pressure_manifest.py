"""Recreate the recorded seed map for the fixed question 4 campaign."""

from __future__ import annotations

import argparse
import gzip
import hashlib
import json
from math import gcd
from pathlib import Path
from tempfile import NamedTemporaryFile


def write_mapping(campaign: dict, destination: Path) -> None:
    formula = campaign["seed_formula"]
    mask = formula["mask"]
    multiplier = formula["multiplier"]
    increment = formula["increment"]
    prefix = formula["round_prefix"]
    rounds = campaign["rounds_per_mother"]
    if (gcd(multiplier, mask + 1) != 1 or mask & (mask + 1)
            or prefix & mask or campaign["mothers"] * rounds > mask + 1):
        raise ValueError("seed formula does not guarantee distinct rounds")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=destination.parent, delete=False) as stream:
        temporary = Path(stream.name)
        with gzip.GzipFile(filename="", mode="wb", fileobj=stream, mtime=0, compresslevel=3) as compressed:
            compressed.write(b"index,mother_index,mother_seed,round,round_seed,group\n")
            for mother in range(campaign["mothers"]):
                group = "validation" if mother % 5 == 4 else "development"
                for index in range(rounds):
                    ordinal = mother * rounds + index
                    seed = prefix | ((ordinal * multiplier + increment) & mask)
                    parent = formula["mother_prefix"] + mother
                    row = f"{ordinal},{mother},{parent},{index + 1},{seed},{group}\n"
                    compressed.write(row.encode("ascii"))
    try:
        if hashlib.sha256(temporary.read_bytes()).hexdigest() != campaign["mapping_sha256"]:
            raise ValueError("regenerated seed map did not match the frozen hash")
        temporary.replace(destination)
    finally:
        temporary.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--campaign", type=Path,
                        default=Path(__file__).with_name("replays") / "q4-pressure-v1" / "campaign.json")
    args = parser.parse_args()
    manifest = args.root / "manifest"
    config = json.loads(args.campaign.read_text())
    destination = manifest / "mapping.csv.gz"
    write_mapping(config, destination)
    (manifest / "campaign.json").write_bytes(args.campaign.read_bytes())
    print(destination)


if __name__ == "__main__":
    main()
