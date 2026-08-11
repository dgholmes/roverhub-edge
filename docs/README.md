# roverhub-edge/docs

Repo-local docs for `roverhub-edge/` — practical guides and reference
material for this repo specifically. Broader architecture/design docs live
in the root repo's `docs/` (see `CLAUDE.md`).

- `guides/` — step-by-step how-tos for setting up and testing this repo's
  code, numbered in the order you'd actually work through them end to end:
  deployment → vendor SDK examples (high-level, then low-level) → the two
  SDK playgrounds → the real robot bridge.
  1. [`01-jetson-wired-network-setup.md`](guides/01-jetson-wired-network-setup.md) — get the Jetson's wired port talking to the robot on a new device: interface discovery, static IP via `nmcli`, verification, troubleshooting. Replicates the exact steps used to bring up the first device.
  2. [`02-vendor-high-level-examples-testing-guide.md`](guides/02-vendor-high-level-examples-testing-guide.md) — running the vendored SDK's raw `high_level/python` examples/`RobotClient` directly, WiFi vs. wired, and the full debugging sequence used to diagnose (and confirm the fix for) a real robot-side firewall blocking wired gRPC.
  3. [`03-vendor-low-level-examples-testing-guide.md`](guides/03-vendor-low-level-examples-testing-guide.md) — the full tested setup sequence (DDS middleware, native libs, `CYCLONEDDS_URI`, wheel install) plus running the vendored `low_level/python` E1-E9 examples directly, and the debugging sequence (tcpdump, UDP firewall fingerprint) that diagnosed DDS data reception being blocked by the same robot-side firewall as gRPC.
  4. [`04-sdk-feature-testing-guide.md`](guides/04-sdk-feature-testing-guide.md) — PyCharm setup and the full SDK feature checklist to exercise via `sdk_playground/` (also see `../sdk_playground/README.md` + `../sdk_playground/GUIDE.md` for setup and the menu-driven walkthrough of `feature_tester.py`/`teleop.py`).
  5. [`05-low-level-sdk-playground-guide.md`](guides/05-low-level-sdk-playground-guide.md) — the fuller usage walkthrough for `low_level_feature_tester.py`'s menu (all 9 examples, including the E3/E7/E9 preconditions and the E9 danger checklist; setup itself is in `../low_level_sdk_playground/README.md`).
  6. [`06-jetson-deployment-testing-guide.md`](guides/06-jetson-deployment-testing-guide.md) — transferring `robot_bridge/` to a Jetson and testing it against the real robot (network setup, phased gRPC-then-DDS test plan, troubleshooting). This is the "main robot bridge" guide — covers both getting the device ready and running/testing `robot_bridge/` itself.
  7. [`07-edge-ssh-and-sync.md`](guides/07-edge-ssh-and-sync.md) — ongoing operations once a device is deployed: passwordless SSH key setup (so commands/tooling can reach it directly), verifying the edge device runs the same code as your dev machine (`scripts/check_edge_sync.sh` — including the `shared/schemas/` drift git *cannot* catch), and checking/applying Dobot SDK updates (`scripts/check_sdk_update.sh`).
  8. [`08-raspberry-pi-deployment.md`](guides/08-raspberry-pi-deployment.md) — **complete standalone** Pi deployment, unboxed Pi to running bridge, no jumping between guides for the main path. Read its §2 before flashing: the Ubuntu-22.04-64-bit requirement is a hard blocker, not a preference (the DDS wheel is `cp310`-only, so Raspberry Pi OS and Ubuntu 24.04 both fail unfixably). Also the first guide to use `git clone` for `shared/` rather than `scp`, now that the root repo has a remote.
  9. [`09-multi-device-operation.md`](guides/09-multi-device-operation.md) — ⚠️ **read before starting a second bridge.** Running two edge devices against one robot has an unguarded duplicate-command hazard: both subscribe to the same MQTT command topic and MQTT delivers to *every* subscriber, so each command executes twice. Covers safe configurations, switch/IP layout, and what real redundancy would require.

  Future guides slot in at 10+.

Helper scripts referenced above live in [`../scripts/`](../scripts/):
`setup_dds_env.sh` (generate CycloneDDS config + env vars by route detection),
`check_edge_sync.sh` (dev ↔ edge drift check), `check_sdk_update.sh` (upstream SDK
version check), `schema_hash.py` (portable schema content hash, used by the sync check).
- `references/` — background material, correspondence, and findings that
  inform decisions but aren't a how-to.
  - [`dobot-feature-request-teleop.md`](references/dobot-feature-request-teleop.md) — the feature request sent to the Dobot SDK team re: continuous velocity teleop, and the investigation behind it.
- `knowledge/` — general concept explainers (Linux, networking, shell, etc.)
  captured while working through this repo's setup, for personal study
  rather than task instructions.
  - [`linux-networking-cheatsheet.md`](knowledge/linux-networking-cheatsheet.md) — `ip link`/`ip addr`/`nmcli` explained, using the real Jetson wired-link diagnosis session as the worked example.
  - [`shell-environment-cheatsheet.md`](knowledge/shell-environment-cheatsheet.md) — `export`/`source`/`echo` explained, using the real stale-`CYCLONEDDS_URI`-across-terminals bug as the worked example.

For the full real-hardware investigation that produced the high-level and
low-level testing guides above — the actual robot-side firewall diagnosis,
from first symptom to confirmed fix — see the root repo's
`docs/audit/2026-07-31-real-hardware-network-blocker-report.md`.
