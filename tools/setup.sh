#!/usr/bin/env bash
# One-step setup for a fresh clone (Linux / macOS). Safe to run again: it only installs
# what is missing.
#
#   tools/setup.sh              Python environment (.venv) with the control software's packages
#   tools/setup.sh --dev        ...plus pytest (and checks for Node.js, used by one test file)
#   tools/setup.sh --firmware   Arduino cores + libraries for both firmwares (needs arduino-cli)
#   tools/setup.sh --isaac      check Isaac Sim / Isaac Lab and add the mirror's package to it
#   tools/setup.sh --cad        separate Python 3.12 env (.venv-cad) for tools/step_to_model.py
#   tools/setup.sh --all        all of the above
#
# Windows: py -m venv .venv && .venv\Scripts\pip install -r requirements.txt
set -euo pipefail
PROJECT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$PROJECT"
ISAACLAB="${ISAACLAB:-$HOME/IsaacLab}"

DEV=0 FIRMWARE=0 ISAAC=0 CAD=0
for a in "$@"; do
    case "$a" in
        --dev) DEV=1 ;;
        --firmware) FIRMWARE=1 ;;
        --isaac) ISAAC=1 ;;
        --cad) CAD=1 ;;
        --all) DEV=1 FIRMWARE=1 ISAAC=1 CAD=1 ;;
        -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
        *) echo "unknown option $a (see tools/setup.sh --help)"; exit 1 ;;
    esac
done
step() { echo; echo "== $*"; }
warn() { echo "   !! $*"; }

# ------------------------------------------------------------------ Python environment
step "Python environment (.venv)"
PY="${PYTHON:-}"
if [ -z "$PY" ]; then
    for c in python3 python; do command -v "$c" > /dev/null && { PY="$c"; break; }; done
fi
[ -n "$PY" ] || { warn "Python 3.10+ not found: install it (python.org or your package manager)"; exit 1; }
"$PY" -c 'import sys; sys.exit(sys.version_info < (3, 10))' \
    || { warn "$("$PY" --version) is too old: need Python 3.10 or newer (set PYTHON=/path/to/python3)"; exit 1; }
if [ ! -x .venv/bin/python ]; then
    echo "   creating .venv with $("$PY" --version)"
    "$PY" -m venv .venv
fi
REQ=requirements.txt; [ "$DEV" = 1 ] && REQ=requirements-dev.txt
.venv/bin/python -m pip install --quiet --upgrade pip
.venv/bin/python -m pip install --quiet -r "$REQ"         # pip skips what is already installed
.venv/bin/python - <<'EOF'
import importlib
for m in ("numpy", "fastapi", "uvicorn", "websockets", "dynamixel_sdk", "serial", "bleak"):
    importlib.import_module(m)
print("   packages OK:", ", ".join(m for m in ("numpy", "fastapi", "uvicorn", "websockets",
                                              "dynamixel_sdk", "pyserial", "bleak")))
EOF
if [ "$DEV" = 1 ]; then
    command -v node > /dev/null && echo "   Node.js $(node --version) found (tests/test_sim_js.py)" \
        || warn "Node.js not found: tests/test_sim_js.py will be skipped (install Node 18+ to run it)"
fi

# Serial port access for the OpenRB (Linux): the user must be in the port's group
if [ "$(uname)" = Linux ]; then
    for g in dialout uucp; do
        if getent group "$g" > /dev/null && ! id -nG | tr ' ' '\n' | grep -qx "$g"; then
            warn "you are not in the '$g' group, which usually owns /dev/ttyACM*: run"
            warn "    sudo usermod -aG $g $USER     (then log out and back in)"
        fi
    done
fi

# Bluetooth PIN header: the ESP32 firmware won't compile without it (kept out of git)
PIN_H=firmware/esp32_ble_bridge/ble_pin.h
if [ ! -f "$PIN_H" ]; then
    cp firmware/esp32_ble_bridge/ble_pin.h.example "$PIN_H"
    warn "created $PIN_H from the example: set your own PIN in it before flashing the XIAO"
fi

# ------------------------------------------------------------------ Arduino firmware
if [ "$FIRMWARE" = 1 ]; then
    step "Arduino cores and libraries (firmware/)"
    if ! command -v arduino-cli > /dev/null; then
        warn "arduino-cli not found. Install it (https://arduino.github.io/arduino-cli/latest/installation/,"
        warn "or your package manager: pacman -S arduino-cli / brew install arduino-cli), then run this again."
    else
        URLS=(https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json
              https://espressif.github.io/arduino-esp32/package_esp32_index.json)
        arduino-cli config init > /dev/null 2>&1 || true            # no-op if a config exists
        for u in "${URLS[@]}"; do
            arduino-cli config dump | grep -q "$u" || arduino-cli config add board_manager.additional_urls "$u"
        done
        arduino-cli core update-index > /dev/null
        # OpenRB-150 (servo controller) and the XIAO ESP32-S3 (Bluetooth bridge: needs core 4.x)
        arduino-cli core list | grep -q "^OpenRB-150:samd" || arduino-cli core install OpenRB-150:samd
        arduino-cli core list | grep -q "^esp32:esp32 *4\." || arduino-cli core install esp32:esp32@4.0.0
        arduino-cli lib list | grep -q "^Dynamixel2Arduino" || arduino-cli lib install Dynamixel2Arduino
        arduino-cli core list | grep -E "OpenRB|esp32" | sed 's/^/   /'
        echo "   check: arduino-cli compile --fqbn OpenRB-150:samd:OpenRB-150 firmware/openrb_ble_bridge"
    fi
fi

# ------------------------------------------------------------------ Isaac Sim / Isaac Lab
if [ "$ISAAC" = 1 ]; then
    step "Isaac Sim / Isaac Lab ($ISAACLAB)"
    if [ ! -x "$ISAACLAB/_isaac_sim/python.sh" ]; then
        warn "Isaac Lab not found at $ISAACLAB (override with ISAACLAB=/path). These are large installs"
        warn "(NVIDIA RTX GPU, Linux) and are done by hand; see isaac/README.md. In short:"
        warn "  1. download Isaac Sim 6.2 (standalone) and unpack it, e.g. to ~/isaacsim"
        warn "  2. git clone -b v3.0.0 https://github.com/isaac-sim/IsaacLab ~/IsaacLab"
        warn "  3. ln -s ~/isaacsim ~/IsaacLab/_isaac_sim"
        warn "  4. cd ~/IsaacLab && CMAKE_POLICY_VERSION_MINIMUM=3.5 ./isaaclab.sh --install"
        warn "     (the CMake variable is needed for robomimic's egl_probe with CMake 4)"
    else
        # isaac/mirror.py talks to server.py over WebSocket from Isaac Sim's own Python
        if (cd "$ISAACLAB" && ./_isaac_sim/python.sh -c "import websockets" > /dev/null 2>&1); then
            echo "   Isaac Sim Python has websockets"
        else
            (cd "$ISAACLAB" && ./_isaac_sim/python.sh -m pip install --quiet websockets)
            echo "   installed websockets into Isaac Sim's Python"
        fi
        (cd "$ISAACLAB" && ./_isaac_sim/python.sh -c "import isaaclab, isaaclab_rl" > /dev/null 2>&1) \
            && echo "   Isaac Lab packages OK" \
            || warn "Isaac Lab packages missing: cd $ISAACLAB && CMAKE_POLICY_VERSION_MINIMUM=3.5 ./isaaclab.sh --install"
        [ -f model/usd/arm/arm.usda ] || warn "no Isaac model yet: run tools/build_isaac_model.sh"
    fi
fi

# ------------------------------------------------------------------ CAD -> meshes tool
if [ "$CAD" = 1 ]; then
    step "CAD tool environment (.venv-cad, Python 3.12)"
    if [ -x .venv-cad/bin/python ]; then
        :
    elif command -v uv > /dev/null; then
        uv venv -q -p 3.12 .venv-cad
    elif command -v python3.12 > /dev/null; then
        python3.12 -m venv .venv-cad
    else
        warn "needs Python 3.12 (or uv: https://docs.astral.sh/uv/) for the OpenCascade wheels"
    fi
    if [ -x .venv-cad/bin/python ]; then
        if command -v uv > /dev/null; then uv pip install -q -p .venv-cad/bin/python -r requirements-cad.txt
        else .venv-cad/bin/python -m pip install --quiet -r requirements-cad.txt; fi
        echo "   run: .venv-cad/bin/python tools/step_to_model.py CAD/ARM.step static/meshes"
    fi
fi

step "Done"
echo "   simulator:   .venv/bin/python server.py --sim     (open http://localhost:8000)"
echo "   real arm:    .venv/bin/python server.py           (OpenRB on USB, 12 V on)"
[ "$DEV" = 1 ] && echo "   tests:       .venv/bin/python -m pytest -q tests"
exit 0
