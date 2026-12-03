#!/usr/bin/env python3
"""Download OBDb vehicle signalsets (https://github.com/OBDb) for local use.

Keeps only signalsets/v3/*.json and LICENSE from every vehicle repository.
Default destination is notes/obdb, which is gitignored: OBDb data is
CC BY-SA 4.0 (credit the OBDb and contributors; share changes alike) and its
maintainers ask to be contacted before a product ships with it, so it is
deliberately not committed to this repository.

Standard library only. Re-running skips repositories already downloaded.
"""

import argparse
import concurrent.futures
import io
import json
import re
import sys
import tarfile
import urllib.request
from pathlib import Path

ORG = "OBDb"
USER_AGENT = "pt-usbtocan-dl-obdb-fetch"
WANTED = re.compile(r"^[^/]+/(signalsets/v3/[^/]+\.json|LICENSE)$")


def read(url, attempts=3):
    request = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    for attempt in range(attempts):
        try:
            with urllib.request.urlopen(request, timeout=60) as response:
                return response.read()
        except OSError:
            if attempt == attempts - 1:
                raise


def list_repos():
    repos = []
    for page in range(1, 20):
        batch = json.loads(read(f"https://api.github.com/orgs/{ORG}/repos?per_page=100&page={page}"))
        if not batch:
            break
        repos += [(r["name"], r["default_branch"]) for r in batch if not r["name"].startswith(".")]
    return repos


def fetch(repo, branch, destination):
    data = read(f"https://codeload.github.com/{ORG}/{repo}/tar.gz/refs/heads/{branch}")
    saved = 0
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as archive:
        for member in archive:
            match = WANTED.match(member.name)
            if member.isfile() and match:
                target = destination / repo / match.group(1)
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(archive.extractfile(member).read())
                saved += 1
    return saved


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--dest", default="notes/obdb", type=Path)
    parser.add_argument("--refresh", action="store_true", help="re-download repositories already present")
    parser.add_argument("--workers", default=8, type=int)
    args = parser.parse_args()

    repos = list_repos()
    todo = [(r, b) for r, b in repos if args.refresh or not (args.dest / r).exists()]
    print(f"{len(repos)} repositories listed, {len(todo)} to download into {args.dest}")
    done = failed = 0
    with concurrent.futures.ThreadPoolExecutor(args.workers) as pool:
        jobs = {pool.submit(fetch, r, b, args.dest): r for r, b in todo}
        for job in concurrent.futures.as_completed(jobs):
            try:
                job.result()
                done += 1
            except Exception as error:  # keep going; a rerun retries what is missing
                failed += 1
                print(f"FAILED {jobs[job]}: {error}", file=sys.stderr)
            if (done + failed) % 50 == 0:
                print(f"  {done + failed}/{len(todo)}")
    print(f"done: {done} downloaded, {failed} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
