# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

"""Validate and import the downstream LVGL patch series with git am.

The CMake caller holds a lock shared by all build directories. Replay in a
temporary repository validates overlapping patches before creating commits
in the module. Failed imports are aborted to restore the clean starting state.
"""

import argparse
import os
import re
import stat
import subprocess
import sys
import tempfile
from pathlib import Path, PurePosixPath


def git(repo, *args):
    result = subprocess.run(
        ["git", "-C", str(repo), *args], capture_output=True, check=False,
    )
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).decode(errors="replace").strip()
        raise RuntimeError(f"git {args[0]} failed: {detail}")
    return result.stdout


def patch_paths(module, patches):
    paths = set()
    for patch in patches:
        records = git(module, "apply", "--numstat", "-z", str(patch)).split(b"\0")
        for record in filter(None, records):
            name = os.fsdecode(record.split(b"\t", 2)[-1])
            path = PurePosixPath(name)
            if (not name or path.is_absolute() or ".." in path.parts
                    or ".git" in path.parts or "\\" in name):
                raise RuntimeError(f"Unsupported patch path in {patch.name}: {name!r}")
            paths.add(name)
    if not paths:
        raise RuntimeError("No file changes in patch series")
    return sorted(paths)


def read_tree(repo, revision, paths):
    """Return regular file contents and executable bits, including absent files."""
    files = dict.fromkeys(paths)
    for entry in git(repo, "ls-tree", "-r", "-z", revision, "--", *paths).split(b"\0"):
        if not entry:
            continue
        metadata, name = entry.split(b"\t", 1)
        mode, kind, oid = metadata.split()
        path = os.fsdecode(name)
        if kind != b"blob" or mode not in (b"100644", b"100755") or path not in files:
            raise RuntimeError(f"Unsupported file type at {path}")
        files[path] = (git(repo, "cat-file", "blob", oid.decode()), mode == b"100755")
    return files


def read_worktree(module, paths):
    files = {}
    for name in paths:
        path = module / name
        for parent in path.parents:
            if parent == module:
                break
            if parent.is_symlink():
                raise RuntimeError(f"Symlink parent at {parent}")
        if path.is_symlink():
            raise RuntimeError(f"Symlink at {path}")
        if not path.exists():
            files[name] = None
        elif not path.is_file():
            raise RuntimeError(f"Expected a regular file at {path}")
        else:
            files[name] = (path.read_bytes(), bool(path.stat().st_mode & stat.S_IXUSR))
    return files


def replay(patches, base_files, paths, temp):
    """Validate every patch and return the expected source contents."""
    repo = temp / "replay"
    repo.mkdir()
    git(repo, "init", "--quiet")
    git(repo, "config", "core.autocrlf", "false")
    for name, content in base_files.items():
        if content is not None:
            data, executable = content
            path = repo / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
            path.chmod(0o755 if executable else 0o644)
    git(repo, "read-tree", "--empty")
    existing = [name for name, content in base_files.items() if content is not None]
    if existing:
        git(repo, "add", "--", *existing)
    for patch in patches:
        try:
            git(repo, "apply", "--index", "--whitespace=nowarn", str(patch))
        except RuntimeError as error:
            raise RuntimeError(f"Cannot replay {patch.name}: {error}") from error
    final_tree = git(repo, "write-tree").decode().strip()
    expected = read_tree(repo, final_tree, paths)
    return expected


def apply_series(module, patch_dir, work_dir):
    patches = sorted(patch_dir.glob("*.patch"))
    if not patches:
        raise RuntimeError(f"No patches in {patch_dir}")
    base = (patch_dir / "base-revision").read_text().strip()
    if re.fullmatch(r"[0-9a-f]{40}", base) is None:
        raise RuntimeError("base-revision must contain a full Git commit SHA")
    top = Path(os.fsdecode(git(module, "rev-parse", "--show-toplevel")).strip()).resolve()
    if top != module:
        raise RuntimeError(f"Expected module repository root, got {module}")
    git(module, "cat-file", "-e", f"{base}^{{commit}}")
    am_state = Path(os.fsdecode(git(module, "rev-parse", "--git-path", "rebase-apply")).strip())
    if not am_state.is_absolute():
        am_state = module / am_state
    rebase_state = Path(os.fsdecode(git(module, "rev-parse", "--git-path", "rebase-merge")).strip())
    if not rebase_state.is_absolute():
        rebase_state = module / rebase_state
    if am_state.exists() or rebase_state.exists():
        raise RuntimeError(
            "LVGL has an active git am or rebase; finish or abort it before building"
        )
    paths = patch_paths(module, patches)
    base_files = read_tree(module, base, paths)
    work_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="lvgl-patches-", dir=work_dir) as directory:
        expected = replay(patches, base_files, paths, Path(directory))
        current = read_worktree(module, paths)
        head = git(module, "rev-parse", "HEAD").decode().strip()
        if current == expected:
            if head == base or read_tree(module, head, paths) != expected:
                raise RuntimeError(
                    "LVGL source contains the patch series without commits. Preserve your edits "
                    f"and use a clean checkout at {base} for git am, or build with "
                    "-DLVGL_APPLY_PATCHES=OFF."
                )
            git(module, "merge-base", "--is-ancestor", base, head)
            print(f"LVGL: {len(patches)} patches already applied as commits")
            return
        if git(module, "diff", "--cached", "--name-only"):
            raise RuntimeError("LVGL has staged changes; preserve them before running git am")
        local_changes = git(module, "diff", "--name-only").decode().splitlines()
        if current != base_files or local_changes:
            changed = sorted(set(local_changes) | {
                path for path in paths if current[path] != base_files[path]
            })
            raise RuntimeError(
                "LVGL has local changes or a partially applied series in: "
                + ", ".join(changed)
                + ". Preserve your edits and reconcile the module before building; "
                "use -DLVGL_APPLY_PATCHES=OFF only for intentional local development."
            )
        if head != base:
            raise RuntimeError(f"LVGL HEAD must be the pinned base {base} before applying patches")
        git(module, "var", "GIT_COMMITTER_IDENT")
        if read_worktree(module, paths) != base_files:
            raise RuntimeError("LVGL changed during validation; retry after editing has stopped")
        try:
            git(module, "am", "--whitespace=nowarn", "--", *map(str, patches))
        except RuntimeError as error:
            if am_state.exists():
                try:
                    git(module, "am", "--abort")
                except RuntimeError as abort_error:
                    raise RuntimeError(f"{error}; rollback failed: {abort_error}") from error
            raise
        if (read_worktree(module, paths) != expected
                or read_tree(module, "HEAD", paths) != expected):
            raise RuntimeError("LVGL verification failed after git am; inspect the module commits")
        print(f"LVGL: Applied {len(patches)} patches with git am from {patch_dir}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--module", type=Path, required=True)
    parser.add_argument("--patch-dir", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    args = parser.parse_args()
    try:
        apply_series(args.module.resolve(), args.patch_dir.resolve(), args.work_dir.resolve())
    except (OSError, RuntimeError) as error:
        print(f"LVGL patches: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
