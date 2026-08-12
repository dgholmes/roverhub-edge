#!/usr/bin/env python3
"""Deterministic content hash of a schema directory, portable across platforms.

    python3 schema_hash.py <dir>      # prints a 12-char hex digest

Used by check_edge_sync.sh to detect drift in `shared/schemas/`.

Still needed after `shared/` was extracted into its own repo (2026-08-11):
provisioning differs per device. Devices cloned per guide 08 section 8 (the Pi)
have real git state, but older ones (the Jetson) carry an scp'd copy with no
git at all -- and a content hash is the only thing that detects drift there.
It also catches a schemas/ edited directly on any device, which git would show
only on the cloned ones.

Why Python rather than `sha256sum | sort | sha256sum`: sha256sum's output format
is not portable. Git Bash on Windows defaults to binary mode and emits
"<hash> *./file"; Linux emits "<hash>  ./file". Both the asterisk and the
differing whitespace alter the text being re-hashed and the sort collation, so an
identical tree hashed on Windows vs Linux produced different digests -- a false
drift report. Normalising that in shell (through an ssh + eval layer, with its
own quoting rules) proved brittle. This does the same job with no format or
quoting surprises: hashlib is hashlib everywhere.

Path separators are normalised to '/' so a Windows checkout and a Linux checkout
of the same content agree. __pycache__ is excluded -- it varies per interpreter
run and is not part of the wire contract.
"""
from __future__ import annotations

import hashlib
import os
import sys


def schema_hash(root: str) -> str:
    paths = []
    for dirpath, _dirnames, filenames in os.walk(root):
        if "__pycache__" in dirpath.replace(os.sep, "/").split("/"):
            continue
        for name in filenames:
            if name.endswith(".py"):
                full = os.path.join(dirpath, name)
                rel = os.path.relpath(full, root).replace(os.sep, "/")
                paths.append((rel, full))

    digest = hashlib.sha256()
    # Sort by normalised relative path so ordering is identical on every host.
    for rel, full in sorted(paths):
        digest.update(rel.encode("utf-8"))
        digest.update(b"\0")
        with open(full, "rb") as handle:
            content = handle.read()
        # Normalise line endings before hashing. A Windows checkout stores CRLF
        # (git converts on checkout -- hence its "LF will be replaced by CRLF"
        # warnings) while a Linux edge device stores LF, so hashing raw bytes made
        # byte-identical-in-git schemas disagree and reported drift permanently:
        # both sides sat on the same commit with clean trees and the checker still
        # cried OUT OF SYNC, which is exactly the false alarm that makes a sync
        # checker get ignored. Python reads either form identically, and the same
        # applies to schemas scp'd from Windows to the Jetson.
        #
        # The trade-off is deliberate: an EOL-only difference is no longer
        # detected. That is not a wire-contract change, so it should not be.
        content = content.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
        digest.update(content)
        digest.update(b"\0")
    return digest.hexdigest()[:12]


def main() -> int:
    if len(sys.argv) != 2:
        print("usage: schema_hash.py <dir>", file=sys.stderr)
        return 2
    root = os.path.expanduser(sys.argv[1])
    if not os.path.isdir(root):
        print("missing", flush=True)
        return 1
    print(schema_hash(root), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
