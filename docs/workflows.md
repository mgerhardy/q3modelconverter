# Workflow Recipes

## Player bundle round-trip

```bash
# Export a full player directory to a single GLB
modelconverter --player -i models/players/padman/ -o padman.glb

# Edit in Blender, then split back to MD3s
modelconverter --player -i padman_edited.glb -o models/players/padman_new/
```

## Batch conversion

```bash
# Convert every MD3 in a mod to GLB for inspection
find wop/ -name '*.md3' | while read f; do
  out="${f%.md3}.glb"
  modelconverter -i "$f" -o "$out" 2>/dev/null && echo "OK $f"
done
```

## LOD generation

```bash
# Generate 2 LOD levels (50% and 25% triangle density)
modelconverter -i weapon.glb -o weapon.md3 --gen-lods 2

# Custom ratios
modelconverter -i weapon.glb -o weapon.md3 \
  --gen-lods 3 --gen-lod-ratios 0.6,0.3,0.1
```

## Shader authoring

```bash
# Apply a hand-authored .shader to a model
modelconverter -i model.glb -o model.md3 --shader-in custom.shader

# Auto-discover shaders from a pk3
modelconverter -i model.glb -o model.md3 --shader-path baseq3/pak0.pk3
```

## CI validation

```bash
# In a GitHub Actions workflow:
modelconverter --validate -i models/players/padman/upper.md3
# Exits non-zero if any format limit is exceeded
```

## Editable World of Padman prefabs

```bash
modelconverter convert prop.glb staging/wop/maps/prop.map
modelconverter convert staging/wop/maps/prop.map prop-preview.glb \
  --map-game wop --game-path ~/dev/oss/worldofpadman
```

Open the MAP in NetRadiant and keep the generated `models/`, `textures/`
and `scripts/` directories alongside `maps/` in the same game data root.
The export fits axis-aligned planes, roundovers and cylinders in the first
pose, projects the original base-color texture onto them and keeps the
rest as an ASE model. It samples the original mesh from three directions
and approximates the resulting volume with solid collision brushes.
Broad, shallow surfaces exposed from above can receive a separate
sloped support brush at the same sampling resolution. This keeps thin
platforms such as cymbals walkable without raising the volume grid
resolution. Very small features can remain visual detail.

The preview uses NetRadiant q3map2. Set `--q3map2 /path/to/q3map2` if it is
outside `PATH`. Open the resulting GLB in a viewer such as F3D.

For a Rats map, compare the height of a placed reference prop with the
input Z size from `modelconverter info prop.glb`. Divide the target
height in Quake units by the reported input height to get `--scale`.
The default glTF-to-MAP scale is 64, so `--scale 320` gives a fivefold
enlargement. Use `modelconverter info prop.glb --scale 320 --json` to
check the candidate size before exporting.

## Static MD3 props

```bash
modelconverter convert prop.glb staging/wop/models/prop.md3 --scale 64
```

For static glTF and GLB inputs, the converter selects a triangle budget,
compacts vertices and splits surfaces to fit Quake 3 renderer buffers
(999 vertices and 1999 triangles per surface, at most 32 surfaces per LOD).
Use `--decimate 0.1` to choose a triangle ratio. `--scale 64` matches the
default scale of GLB to MAP. MD3 otherwise keeps the source scale.

## Check collision in a compiled MAP

```bash
modelconverter trace staging/wop/maps/test.bsp 0,-80,24 0,-40,24 15,15,24
```

The optional half extents sweep a player-sized box against the world
brushes. Omit them to trace a ray against solid brushes. A fraction of
1 means the endpoint is reachable. The command also prints BSP counts.
