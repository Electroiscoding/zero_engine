# Zero Engine

> 📖 **Personal Reflection**: Read the [Developer's Note](DEVELOPER_NOTE.md) on how this game engine came to life.

An ultra-lightweight, zero-dependency 3D game and physics engine written in pure C for 64-bit Linux. Designed specifically for AI coding agents, high-fidelity rendering on low-spec hardware, and rock-solid deterministic simulation.

## Core Features
* **Zero External Dependencies**: Pure C11 linking only system `libX11`, `libGL`, `libc`, and `libm`. No SDL, GLFW, GLAD, GLEW, or GLM.
* **Zero-Malloc Runtime**: Custom 64-byte cache-aligned linear memory arenas and double-buffered scratch allocators backed by Linux `mmap`.
* **Hyper-Math Foundation**: SIMD-accelerated 3D vector and matrix math, with Dual Quaternion skinning to eliminate mesh pinching.
* **Manual GL 3.3 Core Loader**: Direct dynamic dispatch table loaded via `glXGetProcAddressARB`.
* **Headless AI Telemetry**: Native headless simulation mode enabling automated agent-based gameplay verification in milliseconds.

## Quickstart

### Option 1: Standalone Linux Release (No Compilation Needed)
Download the standalone release bundle from [GitHub Releases](https://github.com/Electroiscoding/zero_engine/releases/tag/v0.2.0-multiplayer):
```bash
tar -xzf zero_engine_linux.tar.gz
cd zero_engine_linux
./run.sh
```

### Option 2: Build From Source
```bash
# Compile library, demo, and test suite
make -j$(nproc)

# Run full automated test suite (100% headless pass)
make test

# Launch the game
./build/demo_race_game
```

## How to Play & Controls

### Vehicle Controls
* **W / Up Arrow**: Accelerate / Throttle
* **S / Down Arrow**: Brake / Reverse
* **A / Left Arrow**: Steer Left
* **D / Right Arrow**: Steer Right
* **Spacebar**: Handbrake / Drift
* **C**: Cycle Camera View (Cockpit / Chase Close / Chase Far)
* **R**: Reset Car to Track Centerline
* **Escape**: Pause / Return to Menu

### Multiplayer Setup (LAN / WAN)
* **Host a Room**:
  1. Click **MULTIPLAYER** -> **HOST ROOM**.
  2. Configure your match: Circuit, Time of Day (Daylight, Sunset, Midnight, Overcast), Lap Count, and AI Bot fill.
  3. Manage driver slots: toggle empty slots between `[OPEN]`, `[BOT]`, `[LOCK]`, or `[KICK]` guests.
  4. Once players join, click **[START MATCH]**.
* **Join a Room**:
  * **Via Terminal**: `./run.sh --join <HOST_IP_OR_ROOM_CODE>`
  * **Via In-Game Menu**: Click **MULTIPLAYER** -> **JOIN ROOM**, type the IP address or 6-character room code, and press **Enter**.
* **Playing Across the Internet (WAN)**:
  * Install and activate a mesh network like [Tailscale](https://tailscale.com) (`sudo tailscale up`), then join using the host's 100.x.y.z IP.

## Architecture
See `ZERO_ENGINE_MASTER_ARCHITECTURE.md` for full mathematical derivations, data-oriented memory layouts, and physics specifications.
