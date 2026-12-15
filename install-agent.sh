#!/usr/bin/env bash
# install-agent.sh — Build, configure, and install bolt-switch as a macOS LaunchAgent.
#
# Usage:
#   ./install-agent.sh                    # Interactive setup
#   ./install-agent.sh --edge left --target 1 --dwell 50 --follow
#   ./install-agent.sh --uninstall        # Stop and remove LaunchAgent + binary
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
LABEL="com.local.bolt-switch"
BIN_DIR="$HOME/.local/bin"
BIN_PATH="$BIN_DIR/bolt-switch"
CFG_DIR="$HOME/.config"
CFG_PATH="$CFG_DIR/bolt-switch.conf"
PLIST_DIR="$HOME/Library/LaunchAgents"
PLIST_PATH="$PLIST_DIR/$LABEL.plist"
LOG_PATH="/tmp/bolt-switch.log"
UID_NUM="$(id -u)"

UNINSTALL=false
NON_INTERACTIVE=false
EDGE=""
TARGET=""
DWELL="50"
COOLDOWN="900"
FOLLOW="true"
CTRL="false"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --uninstall) UNINSTALL=true; shift ;;
        --edge)      EDGE="$2"; NON_INTERACTIVE=true; shift 2 ;;
        --target)    TARGET="$2"; NON_INTERACTIVE=true; shift 2 ;;
        --dwell)     DWELL="$2"; shift 2 ;;
        --cooldown)  COOLDOWN="$2"; shift 2 ;;
        --follow)    FOLLOW="true"; shift ;;
        --no-follow) FOLLOW="false"; shift ;;
        --ctrl)      CTRL="true"; shift ;;
        -h|--help)
            sed -n '2,9p' "$0"
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 1
            ;;
    esac
done

if $UNINSTALL; then
    echo "Stopping and removing $LABEL..."
    launchctl bootout "gui/$UID_NUM" "$PLIST_PATH" 2>/dev/null || true
    rm -f "$PLIST_PATH" "$BIN_PATH"
    echo "Removed $PLIST_PATH and $BIN_PATH."
    echo "(Left $CFG_PATH intact; delete it manually if desired.)"
    exit 0
fi

echo "==> Building bolt-switch..."
make -C "$SCRIPT_DIR" all
mkdir -p "$BIN_DIR" "$CFG_DIR" "$PLIST_DIR"
install -m 755 "$SCRIPT_DIR/bolt-switch" "$BIN_PATH"
echo "    Installed: $BIN_PATH"

echo ""
echo "==> Probing Logi Bolt receiver (046d:c548)..."
"$BIN_PATH" --probe || true
echo ""

if ! $NON_INTERACTIVE; then
    read -r -p "Screen edge to trigger switch [left/right/none] (default: left): " input_edge
    EDGE="${input_edge:-left}"

    if [[ "$EDGE" != "none" && "$EDGE" != "off" ]]; then
        read -r -p "Target Easy-Switch host channel for that edge [0/1/2] (default: 1): " input_target
        TARGET="${input_target:-1}"
        read -r -p "Edge dwell time in ms (default: 50, 0 = instant): " input_dwell
        DWELL="${input_dwell:-50}"
        read -r -p "Require Control key held at screen edge? [y/N]: " input_ctrl
        if [[ "${input_ctrl:-n}" =~ ^[Yy]$ ]]; then CTRL="true"; else CTRL="false"; fi
    fi

    read -r -p "Also follow keyboard Fn+1/2 Easy-Switch events? [Y/n]: " input_follow
    if [[ "${input_follow:-y}" =~ ^[Nn]$ ]]; then FOLLOW="false"; else FOLLOW="true"; fi
fi

EDGE="${EDGE:-none}"
if [[ "$EDGE" != "none" && "$EDGE" != "off" && -z "$TARGET" ]]; then
    echo "Error: --target <0|1|2> is required when --edge is '$EDGE'." >&2
    exit 1
fi

echo "==> Writing config: $CFG_PATH"
{
    echo "# bolt-switch configuration (edit and run: launchctl kickstart -k gui/$UID_NUM/$LABEL)"
    echo "follow=$FOLLOW"
    echo "edge=$EDGE"
    if [[ -n "$TARGET" ]]; then
        echo "target=$TARGET"
    fi
    echo "dwell=$DWELL"
    echo "cooldown=$COOLDOWN"
    echo "ctrl=$CTRL"
} > "$CFG_PATH"

echo "==> Writing LaunchAgent: $PLIST_PATH"
cat <<EOF > "$PLIST_PATH"
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>Label</key>
  <string>$LABEL</string>
  <key>ProgramArguments</key>
  <array>
    <string>$BIN_PATH</string>
  </array>
  <key>RunAtLoad</key>
  <true/>
  <key>KeepAlive</key>
  <true/>
  <key>StandardOutPath</key>
  <string>$LOG_PATH</string>
  <key>StandardErrorPath</key>
  <string>$LOG_PATH</string>
</dict>
</plist>
EOF

echo "==> Starting LaunchAgent..."
pkill -x bolt-switch 2>/dev/null || true
launchctl bootout "gui/$UID_NUM" "$PLIST_PATH" 2>/dev/null || true
launchctl bootstrap "gui/$UID_NUM" "$PLIST_PATH"

echo ""
echo "Done! bolt-switch is installed and running."
echo ""
echo "IMPORTANT (macOS permissions):"
echo "  1. Open System Settings -> Privacy & Security -> Input Monitoring"
echo "  2. Click '+' and add: $BIN_PATH"
echo "  3. Turn OFF Flow and Coupled Easy-Switch in Logi Options+ (or quit Options+)."
echo ""
echo "Useful commands:"
echo "  View logs:    tail -f $LOG_PATH"
echo "  Edit config:  \$EDITOR $CFG_PATH && launchctl kickstart -k gui/$UID_NUM/$LABEL"
echo "  Uninstall:    ./install-agent.sh --uninstall"
