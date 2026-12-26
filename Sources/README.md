# Headway: working files
An original photoreal three-lane rail runner for the browser (three.js). Everything ships as one HTML file.

- `src/` game code: `main.js` (track, play, camera, interface logic), `gfx.js` (materials, camera pipeline), `audio.js` (live sound and score), `index.html` (page and styles)
- `blender/` `runner.py` + `runner_textures.py` (runners and motion), `world.py` + `props.py` (track, train, obstacles), `sky.py`, `bake.sh` (light maps)
- `build/` finished models, textures and light maps. `python3 build.py` packs them into `Headway.html` (run `npm i` first; needs numpy, Pillow, OpenCV)
- Test: open with `?manual&demo=900&q=0` to play 15 s on autopilot and draw one frame. `q` is 0, 1 or 2.

## To do
1. Test in play and fix what shows up. 2. Tune exposure, wetness and speed. 3. Replace the drawn facades, mural and poster with photographic ones. 4. Check frame rate on a real graphics card and a phone.

## Credits
Runners: Microsoft Rocketbox avatars (MIT License, Copyright Microsoft Corporation). Motion: mocap.cs.cmu.edu, funded by NSF EIA-0196217. Surfaces, sky and scanned props: Poly Haven (CC0). Type: Barlow Condensed (OFL).
