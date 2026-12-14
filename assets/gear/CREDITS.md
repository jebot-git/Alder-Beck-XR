# Equipment models

| In-game asset | Artist | Original |
| --- | --- | --- |
| Hunting rifle (`hunting*.md3`) | Lucian Pavel | [Hunting Rifle](https://opengameart.org/content/hunting-rifle) |
| Lee Enfield (`enfield*.md3`) | Lucian Pavel | [Bolt action Rifle Lee Enfield](https://opengameart.org/content/bolt-action-rifle-lee-enfield) |
| Lightning (`lightning*.md3`) | LonesomeDucky | [Lightning Pump Action Rifle](https://opengameart.org/content/lightning-pump-action-rifle) |

All three artists released their respective models and textures under [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/).

The display meshes use the original UVs and a 512 × 512 diffuse texture. Each model has a single MD3 rest frame, a normalized display length of one metre and an origin near the grip. Forward is +X in MD3 and −Z after XR64 decoding. Each embedded shader path resolves against the assets directory.

Each firearm is segmented into a static receiver/stock/barrel MD3 plus flush-fitting articulated moving sub-part MD3s (`hunting_{lever,hammer,bolt,gate}.md3`, `enfield_{bolt,mag,safety}.md3`, `lightning_{pump,bolt,lifter,safety}.md3`) via `tools/remodel_gear.py`, preserving original CC0 UVs and `.tga` textures.

To rebuild from the original archives, run Blender with `tools/convert_gear.py` (requires FFmpeg), then run `tools/remodel_gear.py`:

```sh
blender -b --factory-startup --python-exit-code 1 -P tools/convert_gear.py -- hunting '/path/to/Hunting Rifle.fbx'
blender -b --factory-startup --python-exit-code 1 -P tools/convert_gear.py -- enfield '/path/to/FP Hunting Rifle.fbx'
blender -b --factory-startup --python-exit-code 1 -P tools/convert_gear.py -- lightning '/path/to/lightning.glb'
python3 tools/remodel_gear.py
```
