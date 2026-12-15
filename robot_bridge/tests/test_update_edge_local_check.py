"""update_edge.sh's step 1, `_check_local_repo`: a git worktree (where `.git`
is a file) is checked like a normal clone, never skipped as "not a git repo".
The function is cut out of the script and run with bash against throwaway
repos, so nothing is pushed and no device is reached."""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

BASH = shutil.which("bash")
GIT = shutil.which("git")
SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "update_edge.sh"

pytestmark = pytest.mark.skipif(BASH is None or GIT is None, reason="needs bash and git")


def _function() -> str:
    text = SCRIPT.read_text(encoding="utf-8")
    say = re.search(r"^_say\(\) \{.*?\}$", text, re.M).group(0)
    body = re.search(r"^_check_local_repo\(\) \{\n.*?^\}$", text, re.M | re.S).group(0)
    return say + "\n" + body + "\n"


def _git(cwd, *args):
    subprocess.run([GIT, "-c", "user.name=t", "-c", "user.email=t@t", *args], cwd=cwd, check=True,
                   capture_output=True)


def _check(path: Path) -> str:
    r = subprocess.run([BASH, "-c", _function() + 'FAILED=0\n_check_local_repo "$1" repo\n', "_", path.as_posix()],
                       capture_output=True, encoding="utf-8")
    assert r.returncode == 0, r.stderr
    return r.stdout


def test_a_worktree_and_a_clone_are_both_checked(tmp_path):
    main = tmp_path / "main"
    main.mkdir()
    _git(main, "init", "-q")
    _git(main, "commit", "-q", "--allow-empty", "-m", "first")
    _git(main, "worktree", "add", "-q", "-b", "feat", str(tmp_path / "wt"))
    assert (tmp_path / "wt" / ".git").is_file()
    for path in (main, tmp_path / "wt"):
        out = _check(path)
        assert "not a git repo" not in out, out
        assert "no upstream branch" in out, out   # it went on to the real checks
    assert "not a git repo" in _check(tmp_path / "nothing-here")
