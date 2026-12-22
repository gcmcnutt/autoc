"""Shared fail-loud versioned JSON & CSV sidecar I/O helpers (048 T005).

Enforces Constitution Principle V across all 048 sidecars (contracts/sidecar-schemas.md
and contracts/injector-cli.md): every artifact carries format_version == 1 and readers
fail loudly naming both expected and actual versions on mismatch.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any, Iterable, Sequence


def write_versioned_json(path: str | Path, payload: dict[str, Any], *, format_version: int = 1) -> None:
    out = dict(payload)
    out["format_version"] = int(format_version)
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2, sort_keys=False)
        f.write("\n")


def read_versioned_json(path: str | Path, *, expected_version: int = 1) -> dict[str, Any]:
    p = Path(path)
    with open(p, "r", encoding="utf-8") as f:
        obj = json.load(f)
    if not isinstance(obj, dict) or "format_version" not in obj:
        raise ValueError(
            f"{p}: missing required 'format_version' field (expected version {expected_version})"
        )
    actual = obj["format_version"]
    if actual != expected_version:
        raise ValueError(
            f"{p}: format_version {actual!r} unsupported; reader implements version "
            f"{expected_version} (Constitution V: fail-loud)"
        )
    return obj


def write_versioned_csv(
    path: str | Path,
    fieldnames: Sequence[str],
    rows: Iterable[dict[str, Any]],
    *,
    format_version: int = 1,
) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "w", encoding="utf-8", newline="") as f:
        f.write(f"# format_version={int(format_version)}\n")
        writer = csv.DictWriter(f, fieldnames=list(fieldnames))
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def read_versioned_csv(
    path: str | Path, *, expected_version: int = 1
) -> tuple[list[str], list[dict[str, str]]]:
    p = Path(path)
    with open(p, "r", encoding="utf-8", newline="") as f:
        first = f.readline()
        if not first.startswith("# format_version="):
            raise ValueError(
                f"{p}: missing '# format_version={expected_version}' header "
                f"(got {first.strip()!r})"
            )
        raw_ver = first.strip().split("=", 1)[1].strip()
        try:
            actual = int(raw_ver)
        except ValueError as exc:
            raise ValueError(
                f"{p}: malformed format_version {raw_ver!r} (expected {expected_version})"
            ) from exc
        if actual != expected_version:
            raise ValueError(
                f"{p}: format_version {actual} unsupported; reader implements version "
                f"{expected_version} (Constitution V: fail-loud)"
            )
        reader = csv.DictReader(f)
        fieldnames = list(reader.fieldnames or [])
        rows = list(reader)
    return fieldnames, rows
