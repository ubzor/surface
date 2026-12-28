---
name: Textura Workflow
description: Day-to-day work in the Textura repository: what to rebuild after changing engines, firmware, the browser player, the web emulator, the plugin or docs; how the player and emulator web servers behave after a rebuild (no restart needed, just reload the page); which checks follow which change; CI after a push; FM-1 install and HIL; the release flow. Use when deciding the next build or test step after an edit, or when asked whether to restart the server, rebuild the player, reinstall the firmware or run CI.
---

# Working in the Textura repo: rebuild, serve, check

Four independent build lines share `engines/`: the **host tools** (txtest/txrender/txbench/…), the **browser player** (WASM, `build/audition/`), the **FM-1 firmware** (host sim + native app + web emulator in `build/web/`) and the **desktop plugin**. A change touches one or a few lines; run the checks for the line(s) you touched. `AGENTS.md` is the operating manual; where this skill and the code disagree, the code wins.

## The one server rule: never restart to pick up a rebuild

Both web apps are static sites; the server reads each file from disk per request:

- **Player** — `build/audition/` (built by `make tx-player`), port **8000**. Serve with `python3 -m http.server -d build/audition 8000` or, better, `python3 audition/serve.py 8000`: it adds COOP/COEP headers (the browser timer becomes 5 us instead of 100 us, so the CPU meter shows the slowest callback) and accepts the player's ratings POST (to `.local/ratings.json`). Binds 127.0.0.1.
- **Emulator** — `build/web/` (built by `make fw-web`), port **8001**. Serve with `make fw-web-serve` (rebuilds first, then serves, **blocks**) or `python3 -m http.server -d build/web 8001`.

So after `make tx-player` / `make fw-web` the files under `build/` are simply overwritten: **the running server serves the new files at once, no restart. Just reload the page** (hard-reload when in doubt: plain `http.server` sends no cache headers; serve.py sends `Cache-Control: no-store`). Restart the server process only when `serve.py` itself, the port or the served directory changed. Do not iterate with `make fw-web-serve` running (it rebuilds, then blocks); keep a plain http.server up and re-run `make fw-web` as often as needed. A page reload also restarts the audio (press **Start sound** again). Web MIDI works on localhost (Chrome/Edge/Firefox). Run the server in the background (it blocks).

## What to run after what

| Changed | Rebuild / check (in order) |
| --- | --- |
| `engines/tx_eng_*.c`, `engines/tx_core_*` | `make tx-test` (txbintest + txtest with UBSan, no-float source scan, no-64-bit-div libcalls scan, every engine's checks, baselines) → `make tx-render ENGINE=<name> SCENE=<scene>` (WAVs in `build/wav/`; without SCENE the scene is `max`; names: idle tap hold chord cap) → listen in the player (below). If the cost moved: `make tx-bench`, `make tx-budget`. If the sound changed deliberately **and the user approved it by listening**: `make tx-baseline`. |
| A new engine / `engines/tx_engines.c` registry | All of the above; after `make tx-player` the engine appears in the player selector automatically (sliders come from its PARAMS). A host-only engine (FAMILIES' -1 marker in `audition/app.js`) is also heard "on the device" in the web emulator: `make fw-web` then reload the page on 8001 (the emulator is built without TX_APP, so its LS[] table keeps the host-only sounds; the engine-skill "The web emulator" section). |
| `bench/*`, `audition/tx_web.c` | The affected targets; player UI/audio changes: `make tx-player` then `make tx-player-check` (headless Chromium: every engine's worst scene must render the same samples as native). |
| `firmware/src/*` | `make fw-test` (the app on the host: lanes sample-equal to the player, every host script, power cycle, faults, settings A/B, USB name, ports) → `make fm1-app` (Docker + JieLi toolchain: the image fits, sections over 1 KB listed). To the unit: **ask first**, then `tools/tx_install.py build/fm1/textura-app.fwsc` and `make hil` (see FM-1). |
| `firmware/presets.txt` | `make fw-presets` (regenerates `firmware/src/presets.h` and `tests/scripts/presets.txt`). |
| FAMILIES / QUICK in `audition/app.js` | `make fw-landscapes` (writes `firmware/src/landscapes.h` from app.js); `fw-test` keeps the two in agreement. |
| `web/*` (emulator page) | `make fw-web` → `make fw-web-check` (headless Chromium at desktop and phone width). |
| Generated tables | `make tx-tables` (`engines/tx_tables.[ch]`), `make tx-fx-tables`, `make tx-lin-tables` (`engines/tx_src_lin.h`), `make tx-drive-tables`. |
| Fonts | `make fw-fonts` (regenerates `firmware/gen/*.h`). |
| `plugin/*` | `make plugin` (bundles in `build/plugin/bundles/`), `make test-plugin` (coroutine + gate). Cross: `make plugin-win`, `make plugin-linux LINUX_ARCH=x86_64\|aarch64` (Docker). |
| Screenshots | `make docs-img` (from the built emulator; README's and the manual's page/sound shots). |

Build mechanics that explain the timings: the host tools are make file targets — any change under `engines/` triggers a recompile of the tool you run (one cc invocation over all engine sources; seconds to a minute). The player and the emulator are one-shot emcc builds (`sh audition/build.sh`, `sh web/build.sh`): every `make tx-player` / `make fw-web` is a full WASM rebuild (minutes), always from `.local/emsdk`.

## The engine work loop (the common case)

1. Edit in `engines/`.
2. `make tx-test` — green.
3. `make tx-player`; if nothing is listening on 8000, start `python3 audition/serve.py 8000` in the background; open http://localhost:8000 and reload the page.
4. The user plays it and decides keep / tune / drop (numbers alone never justify "better", AGENTS.md section 5).
5. Sound changed deliberately: `make tx-baseline` — **never before** the user approved it by ear.
6. Cost may have moved: `make tx-bench` (worst case, 3 repeats, median kept; also writes `build/bench/calib.json`, which the player's FM-1 estimate meter reads) and `make tx-budget`.
7. Commit one piece (message = what changed and what was tested / not tested; no Claude-Session line), `tools/guard.sh` first, push.

## Locks (why a make target sometimes waits)

The Makefile wraps the timing jobs (tx-calib, tx-bench, tx-budget, tx-grain, tx-audit, tx-player-check, fw-c1map) in the shared `HEAVY` lock (`tools/lock.py`, `build/HEAVY.lockdir` in the main checkout; every worktree shares it) so two agents never measure at once — a busy host makes CPU timings wrong. The FM-1 tools (fm1-timing / fm1-dbg / fm1-cpu / fm1-uitour, `make hil`) take the `DEVICE` lock. You do not manage locks: just run the make target; it waits its turn. `python3 tools/lock.py status` shows who holds what and since when; `LOCK=0` skips (only when you know why).

## What CI does after a push

`.github/workflows/ci.yml` (guard runs first in every code job):

- `host-tests` on arm64 Ubuntu, three parallel parts: `engines` (`make tx-test CC=clang && make tx-libcalls CC=clang`), `pristine` (`make tx-pristine CC=clang`), `firmware-host` (`make fw-test CC=clang`). The required check is the job **`host`**: green only when all three are.
- `firmware`: builds `make fm1-app` in Docker with the JieLi toolchain and the 3 sha256-pinned SDK files; the image's checks (size, RAM, hot code, USB name) must pass; the package is kept as an artifact.
- `web`: `make fw-web-check` in Playwright's own image.
- A Markdown-only PR runs the guard alone (the `docs` job). A failure cancels the whole run.

**Releases**: tag `textura-vX.Y.Z` → `release.yml` (CI gate via `tools/ci_gate.sh`, builds the app with the release version, publishes `textura-app-X.Y.Z.fwsc` + `.json`; notes from `docs/releases/<tag>.md` when it exists). The release is **not done** until `plugin-attach.yml` (run by hand with the tag) has attached the signed macOS `.pkg` + `.zip`, the Windows x64 zip, the Linux x86_64 and aarch64 zips and `Textura-Plugin-Manual.pdf` — check the asset list afterwards (AGENTS.md section 6: every release ships everything for every device).

## The FM-1 (the physical unit)

**Ask before using it** (it may be busy with Frodhes). The path after a firmware change: `make fm1-app` → `tools/tx_install.py build/fm1/textura-app.fwsc` → **`make hil` after every install** (`tools/hil_suite.py`; the rig and the checks are in AGENTS.md section 8; `--presets all` needs `make fw-host` for the host's renders, `--no-host` skips them). The tools take a "Textura" USB port first, never a "Frodhes" one; with two units connected, pin by USB location (`tools/tx_install.py --info`, then `--location 0x…`; a unit it cannot tell apart is refused, exit 7). Never change the M6's gain. `make hil-test` checks the HIL analysis itself on synthetic signals (no hardware).

## A new machine

`make setup` once: the Python venv, the JieLi toolchain (`.local/jieli`), the 3 SDK files (sha256-checked), Emscripten (`.local/emsdk`), Playwright's Chromium (`.local/playwright`), the fonts (`.local/fonts`). Everything stays in `.local/` and is never committed. `make plugin-deps` separately for the plugin's pinned sources (`.local/plugin-deps`).

## Do not

- Commit a `make tx-baseline` update the user has not heard.
- Write into `../frodhes` (read-only: read it, copy files out with their headers).
- Commit binaries, SDKs, audio, `.private/`, `build/`, `.local/` (guard.sh rejects them; CI runs it too).
- Claim "better" from numbers: only listening confirms a sound change.
- Use the FM-1 without asking; run HIL only when nobody else is on the unit.
