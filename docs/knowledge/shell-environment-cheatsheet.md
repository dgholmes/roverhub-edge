# Shell & Environment Variables Cheatsheet (for this project)

Personal-reference notes on `export`, `source`, and `echo` — written from
the actual troubleshooting session where these three commands were the
whole story behind a confusing failure: `python3 e4_imu_state_sub.py`
failed with `can't open configuration file
file:///.../vendor/dobot_quad_sdk/dist/cyclonedds.xml` in one terminal,
even though the exact same setup had already been fixed and confirmed
working in a different terminal a few minutes earlier (see
`../guides/06-jetson-deployment-testing-guide.md` §9).

## The core idea: every shell has its own private copy of "the environment"

An **environment variable** is just a named piece of text (`CYCLONEDDS_URI`,
`PATH`, `ROBOT_IP`, ...) that a running process can read. Each terminal
window / SSH session starts a new shell process, and each shell process
gets its own independent copy of this variable set — set one in terminal A,
and terminal B never sees it, even on the same machine, same user, same
minute. This is exactly what happened here: `setup_cyclonedds_env.sh` was
`source`d successfully in one shell, but the command that actually failed
was run in a **different** shell that had never seen that export — it had
picked up a stale `CYCLONEDDS_URI` from an earlier, unrelated command
(the vendored README's own `export CYCLONEDDS_URI=file://$(pwd)/cyclonedds.xml`
pattern, run once from inside `dist/`, pointing at a file that was never
actually created there).

## `export VAR=value` — define it, and let child processes see it

```bash
export CYCLONEDDS_URI=/tmp/cyclonedds_auto.xml
```

Two things happen here, and it's worth separating them:

1. It sets a shell variable named `CYCLONEDDS_URI` in **this shell**.
2. `export` additionally marks it to be copied into the **environment of
   every child process this shell starts from now on** — every command
   you run, every script, every `python3 ...` invocation.

Without `export` (just `CYCLONEDDS_URI=/tmp/cyclonedds_auto.xml`), the
variable exists in the shell but children can't see it — `python3
e4_imu_state_sub.py` would run in a process that has no idea
`CYCLONEDDS_URI` was ever set. This is a one-way, one-generation street:
parent → child, not child → parent, and not sideways between two sibling
terminals. That one-way rule is *why* a second terminal needs its own
`export`, every time, no matter what the first terminal already has.

**A second real example from this same session:** `source .venv/bin/activate`
also works by `export`ing variables (`PATH`, `VIRTUAL_ENV`) into the current
shell, so that every subsequent `python3`/`pip` command in that terminal
resolves to the venv's copies instead of the system ones. Same mechanism,
same "only this shell, and its future children" scope — which is exactly
why activating a venv in one terminal never activates it in another.

## `source script.sh` vs. `./script.sh` — where does the export land?

This distinction is the one that actually caused the failure, so it's worth
being precise:

- **`./setup_cyclonedds_env.sh`** (or `bash setup_cyclonedds_env.sh`) starts
  a **new child shell process**, runs the script's commands inside *that*
  process, and throws the whole thing away when the script finishes. Any
  `export` the script ran only ever existed in that now-dead child — your
  actual interactive shell never sees it. The script would print
  `✓ Configured CYCLONEDDS_URI=...` and look like it worked, and then the
  very next command in your real shell would act as if nothing happened.

- **`source setup_cyclonedds_env.sh`** (equivalently `. setup_cyclonedds_env.sh`)
  runs the script's commands **directly in your current shell**, no child
  process involved. Its `export CYCLONEDDS_URI=...` becomes *your* shell's
  export, and stays there for every command you run afterward in that same
  terminal.

Same script, same output printed to the screen either way — the only
difference is invisible until the next command tries to use the variable.
That's what makes this bug quiet: nothing about a wrong `./script.sh` looks
wrong at the time.

## `echo $VAR` — the debugging tool, not a setter

```bash
echo $CYCLONEDDS_URI
```

Prints the current shell's value for that variable, right now. It changes
nothing — purely a read. This was the actual diagnostic step that closed
out the failure in this session:

```
$ echo $CYCLONEDDS_URI
file:///home/rover/roverhub/roverhub-edge/vendor/dobot_quad_sdk/dist/cyclonedds.xml
```

That one line proved the shell had a *stale* value pointing at a file that
was never created, rather than the auto-generated
`/tmp/cyclonedds_auto.xml` — instantly separating "the script is broken"
from "this shell never got the memo." Whenever a command that depends on
an env var behaves unexpectedly, `echo $THAT_VAR` before doing anything
else — it's free, it's instant, and it tells you which of "not set,"
"wrong value," or "set correctly" you're actually dealing with.

## The pattern used here

Given a script that must `export` something into the *calling* shell (not
a throwaway child), and a working setup discovered in one terminal that
mysteriously didn't apply in another:

```bash
echo $CYCLONEDDS_URI                              # 1. check what THIS shell actually has
source ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/setup_cyclonedds_env.sh   # 2. re-apply, in THIS shell
echo $CYCLONEDDS_URI                              # 3. confirm it changed
python3 e4_imu_state_sub.py                        # 4. now retry the real command
```

The general rule this generalizes to: **any time a setup step involves
`export`, re-run it — with `source`, not by executing the script — in
every new terminal before relying on it**, and reach for `echo $VAR` first
whenever something that "should already be configured" isn't behaving like
it is.
