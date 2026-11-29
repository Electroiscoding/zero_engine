# Original User Request

## 2026-11-21T08:10:51Z

Use a very large team of agents. Swarm of mega team subagents requested by user.

Implement Phase 5 (Low-Spec High-Fidelity Rendering Pipeline with Cascaded Shadow Maps and Analytical Atmosphere) and Phase 6 (AI Agent Semantic Perception & Declarative Code-as-Scene Graph) in parallel for Zero Engine.

Working directory: /home/soham/teamwork_projects/zero_engine
Integrity mode: benchmark

## Requirements

### R1. Phase 5: Cascaded Shadow Maps (CSM) & Shadow Filtering
- Implement depth FBO generation with 3 directional cascade splits covering near, mid, and far view frustums.
- Implement 4-tap Percentage-Closer Filtering (PCF) in the GLSL PBR shader for smooth, soft contact shadows on integrated and discrete GPUs.
- Seamlessly bind shadow map textures to the main vehicle rendering pass without external dependencies.

### R2. Phase 5: Enhanced Analytical Atmosphere
- Implement dynamic Preetham/Bruneton Rayleigh/Mie scattering parameters driven by sun direction uniforms.
- Dynamic twilight, golden hour, and midday transitions tied to scene clock.

### R3. Phase 6: Declarative Scene Graph Architecture (zero_scene.h, zero_scene.c)
- Implement declarative code-as-scene API (zero_scene_create, zero_entity_spawn_*, zero_scene_render).
- Hierarchical spatial node transformations (parent/child transforms with dirty flag recalculation).
- Zero runtime heap allocation using preallocated entity pools and permanent arenas.

### R4. Phase 6: Headless AI Semantic Perception Interface (zero_inspect.h, zero_inspect.c)
- Provide zero_engine_inspect_scene(scene, buffer, size) returning deterministic, structured JSON snapshots of visible entities, screen-space bounding boxes, physics contacts, camera frustum state, and distance rankings.
- Implement headless deterministic stepping zero_scene_step(scene, dt) allowing autonomous agents and test scripts to verify gameplay without rendering to screen.

### R5. Complete Verification Suite & Backward Compatibility
- Zero compilation warnings with -std=c11 -O2 -Wall -Wextra -Werror.
- Full backward compatibility: all existing 387 test checks must pass.
- New unit tests verifying CSM frustum split calculations, scene graph hierarchy propagation, and semantic perception JSON schema compliance.

## Acceptance Criteria

### Rendering & Shadows
- [ ] Cascaded shadow map FBO generates valid depth textures across 3 frustum cascades.
- [ ] Cook-Torrance shader receives cascade splits and applies 4-tap PCF filtering with zero GPU validation or GL errors.

### Declarative Scene & AI Inspection
- [ ] Scene graph nodes correctly propagate parent-child hierarchical transforms.
- [ ] zero_engine_inspect_scene produces valid, parseable JSON conforming to the structured schema specified in ZERO_ENGINE_MASTER_ARCHITECTURE.md.
- [ ] Headless simulation advances deterministically across 100+ ticks with identical spatial output.

### Build & Integrity Standards
- [ ] make clean && make test compiles with -Werror and passes 100% of checks.
- [ ] Zero runtime dependencies beyond -lX11 -l:libGL.so.1 -lm -lpthread.
- [ ] Zero placeholders, // TODO, or stubs.

## 2026-11-21T09:47:19Z

Use a very large team of agents to construct the complete game within 40 minutes.

Build a complete, high-fidelity standalone 3D Racing Game ("Zero Drift: Apex") built strictly and exclusively on top of the freestanding Zero Engine (`libzero_engine.a`), featuring full game UI pages, multiple camera views, automated AI opponent cars, native synthesized procedural audio, and realistic XPBD vehicle physics.

Working directory: /home/soham/teamwork_projects/zero_engine
Integrity mode: benchmark

## Requirements

### R1. Complete Game Flow & Menus (ZeroUI)
- **Title & Main Menu**: Start Race, Car Selection, Track Selection, Settings, and Quit.
- **In-Game Racing HUD**: Analog/digital speedometer (km/h), RPM tachometer with redline indicator, current gear (Automatic PRND/1-6), lap counter, live position (e.g. 1st / 4), lap time timer, and split-time delta.
- **Pause & End-Race Menus**: Interactive pause overlay with resume/restart/quit options, and a victory/results leaderboard podium displaying final lap times.

### R2. Advanced Vehicle Physics & Automatic Transmission
- Multi-vehicle physical simulation using Zero Engine's XPBD physics solver, Dynamic AABB tree, and vehicle aerodynamics.
- Realistic chassis suspension travel, body roll, downforce, and slip-angle tire friction curves.
- Automatic transmission system with throttle-driven torque curve, automatic upshifting/downshifting, reverse gear, and braking/handbrake mechanics.

### R3. Autonomous AI Opponent Racers ("Automatic Cars")
- Multi-car racing grid (Player + 3 autonomous AI rival cars) navigating the closed-circuit spline track.
- Spline-following steering AI with lateral offset collision avoidance, variable aggressiveness, and throttle/braking cornering speed management.

### R4. High-Fidelity Multi-Camera System & Track Visuals
- Dynamic camera system switchable via key/button:
  1. Third-Person Chase Cam (with speed-sensitive FOV and lag smoothing).
  2. Hood / Bonnet Cam.
  3. First-Person Cockpit View.
  4. Trackside TV Broadcast Cam / Bumper Cam.
- Rich 3D track environment utilizing Zero Engine's CSM (Cascaded Shadow Maps), Bruneton diurnal sky, textured asphalt with red/white rumble curb strips, trackside barriers, and starting line gantry.

### R5. Native Freestanding Audio Synthesizer (No External Libs)
- Native Linux PCM sound synthesis (ALSA / OSS / direct audio output or software-synthesized audio buffers):
  - Procedural RPM pitch-shifted engine roar.
  - Lateral tire slip squeal.
  - Wind noise scaling with vehicle velocity.
  - Menu selection beeps and race countdown chimes.

### R6. Verification & Automated Test Suite
- Full headless integration test verifying:
  - AI cars complete automated laps without getting stuck or flying off track.
  - All HUD telemetry updates deterministically.
  - Zero compilation warnings or errors under `-std=c11 -O2 -Wall -Wextra -Werror`.
  - Backward compatibility with all 430 existing engine unit tests.

## Acceptance Criteria

### Visuals & Camera
- [ ] 4 distinct camera views operable during gameplay with smooth motion damping.
- [ ] CSM 3-cascade directional shadows render properly on track and vehicles with 4-tap PCF.
- [ ] Full racing HUD renders clean speedometer, tachometer, lap timer, and position ranking at 60 FPS.

### Physics & AI Traffic
- [ ] Player car drives with realistic acceleration, steering response, drifting, and braking.
- [ ] At least 3 autonomous AI cars navigate the track simultaneously, avoiding collisions and competing for position.
- [ ] Automatic transmission shifts gears smoothly without manual clutch input.

### Menus & Audio
- [ ] Main menu, Car/Track selection, in-game HUD, Pause menu, and End-Race leaderboard are fully interactive.
- [ ] Native audio synthesizes dynamic engine revs, tire squeals, and UI feedback with zero external libraries.

### Build Integrity
- [ ] Standalone game target compiles via `make race_game` under `-Werror`.
- [ ] 100% of master engine tests pass (`make test`).
- [ ] Zero placeholders or unfinished stubs in submitted code.

