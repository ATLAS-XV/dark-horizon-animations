# DarkHorizon Animations

118 RPG animations for a humanoid character: movement, sword, greatsword, dual blades, spear, bow, shield, magic, torch, lantern, hits, deaths, NPC and enemy clips.

**[Play every clip in your browser](https://darkhorizonproject.com/animations/)**, on [DarkHorizon Project](https://darkhorizonproject.com/).

**Free for any use.** Everything made for this pack is released under [CC0 1.0](LICENSE): use it, change it, sell what you make with it. No credit needed. The one Blender script, `src/check_motion.py`, may also be used under the [GNU GPL 3 or later](LICENSES/GPL-3.0-or-later.txt).

The motion is built on the CC0 Quaternius animation libraries, retargeted to the female mannequin and arranged into gameplay clips.

## Contents

- `export/fbx/` - one FBX per clip, with the character
- `export/DarkHorizon.glb` - the character with every clip in one file
- `export/catalog.json` - clip names, categories, frame counts and loop flags
- `source/DarkHorizon.blend` - Blender source
- `source/Mannequin_F.glb` - the original mannequin
- `viewer/` - a small web viewer with sample weapons

## Preview

On Windows, double-click `START.bat` (needs Python). Or run this in the folder:

```
python -m http.server 8765
```

Then open http://127.0.0.1:8765/viewer/

The viewer loads three.js from unpkg.com, so it needs an internet connection.

## Rig

- Unreal-style bone names: `pelvis`, `spine_01`, `upperarm_l`, `hand_r`, fingers, `thigh_l` and so on
- 65 bones, 30 fps
- Most clips play in place

## Weapons

The FBX and GLB files hold the character only. The weapons you see in the viewer are drawn by the viewer. In your engine, attach your own weapon models to the hand bones:

- Sword, greatsword, spear, staff, lantern: `hand_r`
- Bow, torch: `hand_l`
- Shield: `hand_l`, on the back of the hand, facing outward
- Dual blades: `hand_r` and `hand_l`

`viewer/app.js` shows the exact placement for each one.

## Credits

Mannequin and source motions: [Quaternius](https://quaternius.com), Universal Animation Library and Universal Animation Library 2, Standard editions, CC0 1.0. Their license files are in `source/`.
