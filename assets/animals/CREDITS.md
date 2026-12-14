# Wildlife models

| Runtime model | Original mesh, rig, animation and diffuse textures | Author |
| --- | --- | --- |
| Stag | [Old Deer Male](https://opengameart.org/content/old-deer-male) | CDmir, for the world of Kelgar |
| Doe | [Deer Female](https://opengameart.org/content/deer-female) | CDmir, for the world of Kelgar |
| Boar | [Boar](https://opengameart.org/content/boar) | Teh_Bucket |
| Rabbit | [Rabbit](https://opengameart.org/content/rabbit-0) | CDmir, for the world of Kelgar |

All four source pages identify the assets as [CC0](https://creativecommons.org/publicdomain/zero/1.0/).

The shipped MD3s use resampled source actions, supplementary movement for states absent from the source rigs, and a single opaque TGA atlas per species. The rabbit uses the solid body and eyes, with the separate alpha fur and whisker cards omitted. Body size and motion are approximate game representations.

Each clip contains eight frames. In order they are idle (0–7), walk or hop (8–15), run (16–23), feed (24–31), drink (32–39), rest (40–47), alert (48–55), hurt (56–63), and fall (64–71). Play the fall once and hold frame 71. Each frame has a clip-prefixed name. XR64 decodes the geometry to metres with positive Y up and negative Z forward.

To regenerate a model, download its linked page’s Blender source into a temporary directory, retaining the attachment filename. From the project root run the following command with Blender 5.x and ImageMagick 7 installed.

```sh
blender --factory-startup -b --disable-autoexec /path/to/deer1.blend \
  --python-exit-code 1 -P tools/bake_animals.py -- assets/animals
```

The other source attachment filenames are `doe.blend`, `boar_0.blend`, and `rabbit.blend`.
