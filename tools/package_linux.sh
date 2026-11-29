#!/usr/bin/env bash
set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"

echo "=== BUILDING ZERO ENGINE RELEASE BINARY ==="
make -j"$(nproc)" build/demo_race_game

RELEASE_DIR="$PROJECT_ROOT/release/zero_engine_linux"
APPDIR="$PROJECT_ROOT/release/ZeroEngine.AppDir"

rm -rf "$PROJECT_ROOT/release"
mkdir -p "$RELEASE_DIR/assets"
mkdir -p "$APPDIR/usr/bin"
mkdir -p "$APPDIR/usr/share/icons/hicolor/256x256/apps"

echo "=== ASSEMBLING STANDALONE PORTABLE BUNDLE ==="
cp "$PROJECT_ROOT/build/demo_race_game" "$RELEASE_DIR/zero_race_game"
strip --strip-all "$RELEASE_DIR/zero_race_game"

# Copy assets (excluding intermediate raw_glb sources)
cp -r "$PROJECT_ROOT/assets/models" "$RELEASE_DIR/assets/"
rm -rf "$RELEASE_DIR/assets/models/raw_glb"
cp -r "$PROJECT_ROOT/assets/textures" "$RELEASE_DIR/assets/"
cp -r "$PROJECT_ROOT/assets/audio" "$RELEASE_DIR/assets/"

# Launcher script
cat << 'EOF' > "$RELEASE_DIR/run.sh"
#!/usr/bin/env bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"
export LD_LIBRARY_PATH="$SCRIPT_DIR:$LD_LIBRARY_PATH"
exec ./zero_race_game "$@"
EOF
chmod +x "$RELEASE_DIR/run.sh"

# Documentation
cat << 'EOF' > "$RELEASE_DIR/README.txt"
============================================================
              ZERO ENGINE: APEX RACING (LINUX)
============================================================

SYSTEM REQUIREMENTS:
- OS: Modern 64-bit Linux (Ubuntu, Debian, Fedora, Arch, SteamOS)
- GPU: OpenGL 3.3 Core Profile compatible GPU
- Dependencies: Standard system X11 and GL drivers (pre-installed)

HOW TO RUN:
1. Open a terminal in this directory.
2. Run:
   ./run.sh

CONTROLS:
- W / Up Arrow:     Throttle
- S / Down Arrow:   Brake / Reverse
- A / Left Arrow:   Steer Left
- D / Right Arrow:  Steer Right
- Spacebar:         Handbrake (Drift)
- Left Shift:       Nitro Boost / Shockwave
- C:                Cycle Camera View (Follow, Hood, Drone)
- P:                Pause Game
- ESC:              Main Menu / Quit

MULTIPLAYER ROOMS:
1. To Host a Room:
   Select "Multiplayer" -> "Host Room" in the UI, or launch directly via CLI:
   ./run.sh --host --name "HostPilot" --car 0 --track 0
   Share the generated 6-character Room Code with friends on your LAN or WAN.

2. To Join a Room:
   Select "Multiplayer" -> "Join Room" in the UI, or launch directly via CLI:
   ./run.sh --join <ROOM_CODE_OR_IP> --name "Challenger" --car 1
   Supports Crockford Base32 6-character codes (e.g. APEX01) or IPv4 (e.g. 192.168.1.50).

CLI OPTIONS:
  --host                 Host a multiplayer room immediately
  --join <code_or_ip>    Join a multiplayer room by room code or IP address
  --name <player_name>   Set your driver callsign
  --car <0-3>            Select car (0: Roadster, 1: Chiron, 2: GT3 RS, 3: Jesko)
  --track <0-2>          Select circuit (0: Alpine GP, 1: Sunset Ridge, 2: Neon Harbor)
  --port <port_number>   UDP port (default: 27960)
============================================================
EOF

echo "=== CREATING APPIMAGE APPDIR SPECIFICATION ==="
cp "$RELEASE_DIR/zero_race_game" "$APPDIR/usr/bin/zero_race_game"
cp -r "$RELEASE_DIR/assets" "$APPDIR/usr/bin/"

cat << 'EOF' > "$APPDIR/AppRun"
#!/usr/bin/env bash
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE/usr/bin"
exec ./zero_race_game "$@"
EOF
chmod +x "$APPDIR/AppRun"

cat << 'EOF' > "$APPDIR/zero_engine.desktop"
[Desktop Entry]
Type=Application
Name=Zero Engine Racing
Comment=Next-Gen 60 FPS AAA Linux Racing Game
Exec=zero_race_game
Icon=zero_engine
Categories=Game;Simulation;
Terminal=false
EOF

# Create a clean fallback icon
convert -size 256x256 xc:#121316 \
  -fill "#E63956" -draw "circle 128,128 128,24" \
  -fill "#00D9FF" -draw "polygon 128,64 192,192 64,192" \
  "$APPDIR/zero_engine.png" 2>/dev/null || touch "$APPDIR/zero_engine.png"

echo "=== PACKAGING RELEASE ARCHIVE ==="
cd "$PROJECT_ROOT/release"
tar -czvf "zero_engine_linux.tar.gz" zero_engine_linux

echo "============================================================"
echo "SUCCESS: Standalone Linux distribution ready in:"
echo "  Archive: $PROJECT_ROOT/release/zero_engine_linux.tar.gz"
echo "  Folder:  $PROJECT_ROOT/release/zero_engine_linux/"
echo "  AppDir:  $PROJECT_ROOT/release/ZeroEngine.AppDir/"
echo "============================================================"
