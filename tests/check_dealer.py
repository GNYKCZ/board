"""Compare seeded dealer output with the Python implementation and run actual C."""
import os
from pathlib import Path
import secrets
import subprocess
from unittest.mock import patch

import yaml
from check_round_runtime import PrimeModulusEvidence, SecureTruncation, TwoPartySharing, parse_prime_certificate
from export_client_fixture import BOARD
from export_dealer_kat import IDENTITY, KEYS, MODULUS, STEPS, digest, masks, oracle, write_fixture
from secure_control.crypto.seeded_material import PREAUTHORIZED_PROFILE_V2, SeededContext, dealer_corrections


def main():
    config = BOARD.parent / "secure_pid_hvac/configs/mcu_prime_128_pocklington.yaml"
    evidence = yaml.safe_load(config.read_text(encoding="utf-8"))["evidence"]
    evidence["certificate"] = parse_prime_certificate(evidence["certificate"])
    trunc = SecureTruncation(TwoPartySharing(MODULUS), 16, 64, PrimeModulusEvidence(**evidence))
    contexts = tuple(SeededContext(*IDENTITY, role, MODULUS, (4, 2, 1),
                                  (16, 16, 16, 16, 16, 16, 32, 16, 32, 32), 64,
                                  PREAUTHORIZED_PROFILE_V2) for role in range(2))
    assert all(ctx.digest() == digest(role) for role, ctx in enumerate(contexts))
    for case, step in enumerate(STEPS):
        samples = (int.from_bytes(raw, "big") for raw in masks(case))
        with patch.object(secrets, "randbelow", side_effect=lambda width: next(samples) & (width - 1)):
            expected = dealer_corrections(KEYS, contexts, step, trunc)
        assert oracle(case, step) == b"".join(word.to_bytes(16, "big") for word in expected)

    folder = BOARD / "tests/Build/dealer"
    write_fixture(folder)
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
    client = BOARD / "client"
    includes = (folder, BOARD / "Common", client / "Material", client / "Tests")
    sources = (BOARD / "Common/field.c", BOARD / "Common/wire_identity.c", client / "Material/client_dealer.c",
               client / "Tests/dealer_benchmark.c", BOARD / "tests/dealer_host.c")
    target = folder / "dealer.exe"
    subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                    *[arg for path in includes for arg in ("-I", str(path))],
                    *map(str, sources), "-o", str(target)], env=env, check=True)
    subprocess.run([str(target)], env=env, check=True)
    print("Dealer: Python and C match 8 steps / 104 residues; boundary, retry and RNG failure checks passed")


if __name__ == "__main__":
    main()
