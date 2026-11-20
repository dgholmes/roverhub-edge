"""Saving FAST-LIO2's map: the one step that must happen BEFORE anything is stopped.

FAST-LIO2 (our ROS 2 branch) writes its map only when /map_save is called
while it is running. Ctrl+C -- or SIGINT from a supervisor -- saves nothing
(guide 12 sec. 5: the shutdown save reads a buffer this branch never fills).
So on Stop & save the survey controller calls `save_fastlio_map()` first,
then stops the recorders and FAST-LIO2, then hands the directory to
`process_survey`. process_survey refuses a survey without the map, and says
why.

The map goes to FAST-LIO2's `map_file_path` parameter, which the controller
sets when it starts FAST-LIO2 (start.sh: `-p map_file_path:=...`); point it at
`<survey_dir>/map.pcd`. `publish.map_en` must stay true, or the file is empty.

The service is called with ROS sourced the way scripts/survey/env.sh sources it.
Success is judged by the FILE, not the service's answer: it must exist, be
newer than the call, be non-empty, and stop growing.

The rebuild (rebuild.py) calls the same function for ITS FAST-LIO2, in its own
ROS domain: `prelude` (shell, run after env.sh) and `env` (the process
environment) carry that domain, so the call reaches the rebuild's /map_save and
never a live survey's or a hand replay's.
"""
from __future__ import annotations

import asyncio
import shlex
import time
from pathlib import Path
from typing import Dict, Optional

from .common import PipelineError

EDGE_ROOT = Path(__file__).resolve().parent.parent
ENV_SCRIPT = EDGE_ROOT / "scripts" / "survey" / "env.sh"
SERVICE_CALL = "ros2 service call /map_save std_srvs/srv/Trigger"


def save_command(env_script: Path, timeout_s: float, prelude: str = "") -> str:
    """The shell line that calls /map_save: env.sh, then `prelude` (e.g. the
    rebuild's `export ROS_DOMAIN_ID=78 ...`), then the call."""
    return ". {} >/dev/null 2>&1; {}timeout {} {}".format(
        shlex.quote(str(env_script)), prelude, int(timeout_s), SERVICE_CALL)


async def save_fastlio_map(pcd_path: Path, timeout_s: float = 60.0, settle_s: float = 2.0,
                           env_script: Optional[Path] = None, command: Optional[str] = None,
                           wait_s: Optional[float] = None, prelude: str = "",
                           env: Optional[Dict[str, str]] = None) -> int:
    """Call /map_save and wait for `pcd_path` to be written; its size in bytes.
    Raises PipelineError, in plain words, when the map did not arrive. Call it
    while FAST-LIO2 is still running."""
    pcd_path = Path(pcd_path)
    before = pcd_path.stat().st_mtime if pcd_path.exists() else None
    called = time.time()
    shell = command or save_command(env_script or ENV_SCRIPT, timeout_s, prelude)
    process = await asyncio.create_subprocess_exec(
        "bash", "-c", shell, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
        env=env)
    try:
        output, _ = await asyncio.wait_for(process.communicate(), timeout_s + 15)
    except asyncio.TimeoutError:
        process.kill()
        await process.wait()
        raise PipelineError("FAST-LIO2 did not answer /map_save within {:.0f} s; it may have "
                            "stopped. Nothing is deleted -- check {}".format(timeout_s, pcd_path)
                            ) from None
    text = output.decode("utf-8", "replace").strip()
    # The service writes the file before answering, but a big map is still
    # being flushed when the answer arrives: wait for it to stop growing.
    deadline = time.monotonic() + (wait_s if wait_s is not None else max(settle_s * 5, 10.0))
    last = -1
    while time.monotonic() < deadline:
        if pcd_path.exists():
            st = pcd_path.stat()
            fresh = before is None or st.st_mtime > before or st.st_mtime >= called - 1
            if fresh and st.st_size > 0 and st.st_size == last:
                return st.st_size
            last = st.st_size
        await asyncio.sleep(settle_s)
    if not pcd_path.exists():
        raise PipelineError("FAST-LIO2 did not write its map to {} (service said: {}). "
                            "Is FAST-LIO2 running with map_file_path set there?".format(
                                pcd_path, text[-200:] or "nothing"))
    if pcd_path.stat().st_size == 0:
        raise PipelineError("FAST-LIO2 wrote an empty map: publish.map_en must stay true "
                            "(guide 12 sec. 5)")
    raise PipelineError("FAST-LIO2's map at {} did not change after /map_save (service said: "
                        "{})".format(pcd_path, text[-200:] or "nothing"))
