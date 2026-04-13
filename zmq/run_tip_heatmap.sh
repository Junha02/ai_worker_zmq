#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HEATMAP_PY="${SCRIPT_DIR}/tip_heatmap.py"

# ── Colour helpers ───────────────────────────────────────────────
RED='\033[0;31m'; GRN='\033[0;32m'; YEL='\033[1;33m'
CYN='\033[0;36m'; RST='\033[0m'; BLD='\033[1m'

ok()   { printf "  ${GRN}✔${RST}  %s\n" "$*"; }
warn() { printf "  ${YEL}⚠${RST}  %s\n" "$*"; }
fail() { printf "  ${RED}✖${RST}  %s\n" "$*"; exit 1; }
info() { printf "  ${CYN}→${RST}  %s\n" "$*"; }

echo ""
printf "${BLD}╔══════════════════════════════════════════════════╗${RST}\n"
printf "${BLD}║   SH-5  Fingertip Pressure Heatmap  —  Setup    ║${RST}\n"
printf "${BLD}╚══════════════════════════════════════════════════╝${RST}\n"
echo ""

# ── 1. Detect DISPLAY ────────────────────────────────────────────
info "Detecting X display …"

if [ -z "${DISPLAY:-}" ]; then
    # Try noVNC's :99 first (common on ARM + Docker setups)
    if xdpyinfo -display :99 >/dev/null 2>&1; then
        export DISPLAY=:99
        ok "Auto-detected noVNC display  →  DISPLAY=:99"
    elif xdpyinfo -display :0 >/dev/null 2>&1; then
        export DISPLAY=:0
        ok "Auto-detected local display  →  DISPLAY=:0"
    else
        fail "No X display found. Start noVNC first or set DISPLAY manually."
    fi
else
    if xdpyinfo -display "${DISPLAY}" >/dev/null 2>&1; then
        ok "Using existing DISPLAY=${DISPLAY}"
    else
        warn "DISPLAY=${DISPLAY} is set but unreachable — probing alternatives …"
        if xdpyinfo -display :99 >/dev/null 2>&1; then
            export DISPLAY=:99
            ok "Switched to noVNC display  →  DISPLAY=:99"
        elif xdpyinfo -display :0 >/dev/null 2>&1; then
            export DISPLAY=:0
            ok "Switched to local display  →  DISPLAY=:0"
        else
            fail "No reachable X display found."
        fi
    fi
fi

# ── 2. XDG_RUNTIME_DIR (suppresses Qt warning) ──────────────────
if [ -z "${XDG_RUNTIME_DIR:-}" ]; then
    export XDG_RUNTIME_DIR="/tmp/runtime-$(id -u)"
    mkdir -p "${XDG_RUNTIME_DIR}"
    chmod 0700 "${XDG_RUNTIME_DIR}"
    ok "XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR}"
else
    ok "XDG_RUNTIME_DIR already set"
fi

# ── 3. xhost access (best-effort) ───────────────────────────────
info "Allowing local X11 connections …"
if command -v xhost >/dev/null 2>&1; then
    if xhost +local: >/dev/null 2>&1; then
        ok "xhost +local: succeeded"
    else
        warn "xhost +local: failed (may still work with open auth)"
    fi
else
    warn "xhost not found — skipping (install x11-xserver-utils if needed)"
fi

# ── 4. Verify Qt can initialise ─────────────────────────────────
info "Verifying Qt on DISPLAY=${DISPLAY} …"
if python3 -c "
from PyQt5.QtWidgets import QApplication; import sys
app = QApplication(sys.argv); app.quit()
" 2>/dev/null; then
    ok "PyQt5 initialised successfully"
else
    fail "PyQt5 cannot connect to DISPLAY=${DISPLAY}. Check your X server / noVNC."
fi

# ── 5. Check ROS 2 environment ──────────────────────────────────
info "Checking ROS 2 …"
if python3 -c "import rclpy" 2>/dev/null; then
    ok "rclpy available"
else
    fail "rclpy not found — source your ROS 2 workspace first."
fi

if python3 -c "from control_msgs.msg import DynamicJointState" 2>/dev/null; then
    ok "control_msgs available"
else
    fail "control_msgs not found — apt install ros-\${ROS_DISTRO}-control-msgs"
fi

ROS_DOMAIN="${ROS_DOMAIN_ID:-0}"
ok "ROS_DOMAIN_ID=${ROS_DOMAIN}"

# ── 6. Launch ────────────────────────────────────────────────────
echo ""
printf "${BLD}──────────────────────────────────────────────────${RST}\n"
info "Launching Fingertip Pressure Heatmap …"
echo ""

exec python3 "${HEATMAP_PY}" "$@"
