# Headway

A photoreal three-lane 3D rail runner for the browser (Three.js) that ships as **one single self-contained HTML file**.

**Play live:** https://headway-surfers.web.app

![Headway train and obstacles preview](Train%20and%20obstacles%20preview.jpg)

## Built in 1 Prompt

Created from a single prompt (`"make a hyper realistic subway surfers game"`) using **Claude Code Opus 5.6 Max** on [Flowith](https://flowith.io/).

## Highlights

- **Single HTML file (`public/index.html`)** — packs all GLB models, PBR textures, HDRI sky, Cycles-baked lightmaps, mocap runners, fonts, and bundled Three.js into one portable file.
- **325 lines of runtime code (`Sources/src/`)**:
  - `main.js` (179 lines) — track streaming, obstacle/train spawning, runner physics, power-ups (Drone Lift, Hard Hat, Coil Magnet, Express Pass), patrol drone AI, and HUD.
  - `gfx.js` (86 lines) — custom WebGL2 HDR camera pipeline with SSAO, 6-pass bloom, velocity motion blur, sun flare, ACES tonemapping, dynamic tunnel eye-adaptation, procedural wet puddles, train grime, and curved world bend.
  - `audio.js` (33 lines) — 100% live-synthesized Web Audio API (zero MP3/WAV files): adaptive 122 BPM electronic score, train horns, tunnel reverb, drone buzz, and surface-aware footsteps (gravel, tunnel concrete, metal train roofs).
  - `index.html` (27 lines) — responsive desktop & mobile UI.
- **Blender asset & lightmap pipeline (`Sources/blender/`)** — procedural world chunks (`cutA`, `cutB`, `bridge`, `portalIn`, `tunnel`, `station`, `portalOut`, `viaduct`), Cycles lightmap baking, and Rocketbox avatar animations.

## Play Locally

Open `public/index.html` directly in any modern browser with WebGL 2, or serve the `public/` directory locally:

```bash
npx serve public
```

## Rebuild from Source

```bash
cd Sources
npm install
# Requires Python 3 with numpy, Pillow, and OpenCV
python3 build.py ../public/index.html
```

## Controls

- **Desktop:** Arrow keys or `WASD` to change lanes, jump, and roll · `P` / `Esc` to pause · `M` to mute
- **Mobile:** Swipe left/right/up/down

## Credits

- **Runners:** Microsoft Rocketbox avatars (MIT License, Copyright Microsoft Corporation)
- **Motion:** [mocap.cs.cmu.edu](http://mocap.cs.cmu.edu) (NSF EIA-0196217)
- **Surfaces, sky & scanned props:** [Poly Haven](https://polyhaven.com/) (CC0)
- **Typeface:** Barlow Condensed (OFL)
