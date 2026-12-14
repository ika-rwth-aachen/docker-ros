#!/usr/bin/env python

import argparse
import pathlib
import subprocess
from typing import List, Optional


def find_dot_repos(search_path: str, clone_path: Optional[str] = None) -> List[pathlib.Path]:

    repos = list(pathlib.Path(search_path).glob("**/*.repos"))
    if clone_path is not None:
        repos.extend(list(pathlib.Path(clone_path).glob("**/*.repos")))
    return repos

def is_file_empty(filename):
    """Check if file is empty, allowing blank spaces."""
    try:
        with open(filename, 'r') as file:
            content = file.read().strip()
            return len(content) == 0
    except Exception as e:
        print(e)
        # Exception gets raised later
        return False

def import_dot_repos(dot_repos: pathlib.Path, clone_path: str, skip_existing: bool = False):

    cmd = ["vcs", "import", clone_path, "--recursive"]
    if skip_existing:
        cmd.append("--skip-existing")
    with open(str(dot_repos), "r") as f:
        proc = subprocess.run(cmd, stdin=f)
        if proc.returncode != 0:
            # Ignore empty .repos files
            if not is_file_empty(dot_repos):
                raise RuntimeError("vcs import failed")
            else:
                print(f"Ignored empty .repos file: {dot_repos}")

def main():

    parser = argparse.ArgumentParser(description="Recursively import repositories listed in *.repos files using vcstool")
    parser.add_argument("search_path", nargs="?", default=".", help="directory to search for *.repos files")
    parser.add_argument("clone_path", nargs="?", default=".", help="directory to clone repositories into (also searched)")
    parser.add_argument("--max-depth", type=int, default=-1,
                        help="maximum recursion depth: 0 only imports *.repos files found initially (e.g., in the target "
                             "repository), 1 additionally imports *.repos files found in the repositories cloned by "
                             "those, etc.; negative values mean unlimited (default)")
    args = parser.parse_args()

    # import *.repos files level by level, so that each file's depth is known:
    # files that appear after importing level n originate from repositories cloned at level n
    imported_repos = []
    depth = 0
    next_repos = set(find_dot_repos(args.search_path, args.clone_path))

    while next_repos:

        if 0 <= args.max_depth < depth:
            for dot_repos in sorted(next_repos):
                print(f"Skipped .repos file exceeding max depth {args.max_depth}: {dot_repos}")
            break

        for dot_repos in sorted(next_repos):
            import_dot_repos(dot_repos, args.clone_path, skip_existing=depth > 0)
            imported_repos.append(dot_repos)

        depth += 1
        next_repos = set(find_dot_repos(args.search_path, args.clone_path)) - set(imported_repos)

    print(" ".join([str(dot_repos) for dot_repos in imported_repos]))


if __name__ == "__main__":
    main()
