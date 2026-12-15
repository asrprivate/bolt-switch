# bolt-switch

Standalone, zero-dependency **offline Logitech Flow & Coupled Easy-Switch** for macOS.

Switches all paired Logi Bolt keyboards, mice, and trackballs together between Macs using raw **HID++ 2.0** (`Feature 0x1814 ChangeHost`) directly over the Logi Bolt USB receiver (`046d:c548`).

- **Zero network / zero UDP / zero cloud:** Works even on locked-down or managed Macs with VPN clients, endpoint security / EDR tools, strict host firewalls, or unreliable cloud discovery.
- **Zero Logi Options+ dependency:** Eliminates Options+'s `"Logitech Bolt receiver"` host-name mismatch bug, 425 ms live cookie check, and 2–2.5 s handoff dead zone.
- **Zero external dependencies:** Single C file compiled with Apple's built-in `clang` (`IOKit`, `CoreFoundation`, `CoreGraphics`).
- **Auto-discovers any Bolt device:** Dynamically queries all 6 Bolt receiver slots (`1..6`) via `IRoot (0x0000)` — works with MX Mechanical, MX Keys, MX Ergo S, MX Master, Lift, etc., with no hardcoded SKUs or slot numbers.

## Requirements

- macOS (Apple Silicon or Intel) with Xcode Command Line Tools (`xcode-select --install`)
- One Logi Bolt USB receiver (`046d:c548`) per Mac, with your devices paired to matching Easy-Switch channel numbers on both Macs (e.g., Channel `0` = Mac 1, Channel `1` = Mac 2)

## Quickstart (Recommended: LaunchAgent Installer)

On **each** Mac:

```bash
git clone <your-repo-url> bolt-switch
cd bolt-switch
./install-agent.sh
```

The installer compiles `bolt-switch`, installs it to `~/.local/bin/bolt-switch`, probes your Bolt receiver so you can see your devices and current host channel, prompts for your screen edge / target host, writes `~/.config/bolt-switch.conf`, and installs a per-user login `LaunchAgent`.

Non-interactive install examples:
```bash
# Mac 1 (host 0) — mouse off LEFT edge switches to Mac 2 (host 1):
./install-agent.sh --edge left --target 1 --dwell 50 --follow

# Mac 2 (host 1) — mouse off RIGHT edge switches to Mac 1 (host 0):
./install-agent.sh --edge right --target 0 --dwell 50 --follow
```

### macOS Permissions
1. Open **System Settings → Privacy & Security → Input Monitoring**.
2. Click **`+`** and add `~/.local/bin/bolt-switch` (or your terminal app when running manually).
3. Turn **OFF** Flow and Coupled Easy-Switch in Logi Options+ (or quit Options+) so it doesn't race with `bolt-switch`.

> **Note:** If you recompile `bolt-switch`, macOS TCC tracks the binary's signature/hash, so you may need to toggle `bolt-switch` off and back on in **Input Monitoring** after rebuilding.

## Manual Build & Usage

```bash
make                  # native arch
make universal        # universal arm64 + x86_64 binary
```

Or directly with `clang`:
```bash
clang -O2 -Wall -Wextra -framework IOKit -framework CoreFoundation -framework CoreGraphics bolt-switch.c -o bolt-switch
```

Examples:
```bash
# Read-only probe of connected Bolt devices and current host channels:
./bolt-switch --probe

# Foreground test:
./bolt-switch --follow --edge left --target 1

# Background daemon mode (logs to /tmp/bolt-switch.log):
./bolt-switch -d --follow --edge left --target 1

# Require Control key held when hitting screen edge, 0ms dwell:
./bolt-switch --follow --edge left --target 1 --ctrl --dwell 0

# One-shot switch all paired 0x1814 devices to host channel 1:
./bolt-switch --switch 1

# Check / temporarily stop / start / restart Logi Options+ agent (reversible):
./bolt-switch --status-options
./bolt-switch --stop-options
./bolt-switch --start-options
./bolt-switch --restart-options
```

## Configuration (`~/.config/bolt-switch.conf`)

Loaded automatically on startup (CLI flags override config values):

```ini
follow=true
edge=left
target=1
dwell=50
cooldown=900
ctrl=false
```

After editing `~/.config/bolt-switch.conf`, reload the LaunchAgent:
```bash
launchctl kickstart -k "gui/$(id -u)/com.local.bolt-switch"
```

## Managing / Upgrading / Uninstalling

```bash
# Upgrade to the latest version from GitHub (downloads, compiles, replaces binary, restarts daemon):
bolt-switch --upgrade

# Watch logs:
tail -f /tmp/bolt-switch.log

# Stop and remove LaunchAgent + installed binary:
./install-agent.sh --uninstall
```

## Safeguards Built In

- **Mouse-drag guard:** Suppresses edge switching while the left mouse button is held (dragging windows or selecting text).
- **Trackball/mouse-first parallel dispatch:** Fires `SetCurrentHost` to pointing devices first and keyboards immediately after (0 ms gap), followed by a 20 ms wake-backup frame for sleeping Bolt devices.
- **USB hotplug / sleep-wake auto-reconnect:** Automatically detaches and re-scans slots if your dock is unplugged/replugged or USB resets on sleep/wake.
- **24 px return-bounce nudge:** Moves the cursor 24 px away from the edge on switch so returning doesn't immediately re-trigger.
- **Options+ coexistence:** Strictly filters `0x1814` events to `sw_id == 0` so Options+ `GetHostInfo()` polls are ignored.

## License

MIT
