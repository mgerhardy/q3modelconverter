# CLI Reference

## Usage

```
modelconverter [options] -i <input> -o <output>
modelconverter convert <input> <output> [options]
modelconverter --info -i <file>
modelconverter info <file> [--scale <N>] [--topology] [--json]
modelconverter --validate -i <file>
modelconverter --player -i <dir> -o <output>
modelconverter trace <map.bsp> <start x,y,z> <end x,y,z> [half-x,half-y,half-z]
```

## Options

| Flag | Description |
|------|-------------|
| `-i, --input <path>` | Input model or player directory |
| `-o, --output <path>` | Output model, map source, or player directory |
| `--fps <N>` | glTF animation sample rate (default 15) |
| `--skin` | Emit a `.skin` sidecar file |
| `--shader` | Emit a `.shader` sidecar file |
| `--shader-in <path>` | Apply an existing `.shader` file to the model |
| `--skin-in <path>` | Apply an existing `.skin` file to the model |
| `--no-auto-skin` | Don't auto-discover `.skin` files |
| `--no-auto-shader` | Don't auto-discover `.shader` files |
| `--player` | Force player-bundle mode |
| `--subdivide <N>` | Apply N iterations of Loop subdivision |
| `--decimate <R>` | QEM decimation keeping R×100% of triangles. Controls ASE detail density for MAP export |
| `--scale <N>` | Output units per input unit for MAP or static glTF to MD3. With `info`, preview the scaled bounds. Defaults to 64 for glTF/GLB to MAP and 1 otherwise. `--map-scale` is an alias |
| `--q3map2 <path>` | NetRadiant compiler for MAP previews (default `q3map2`) |
| `--map-game <name>` | q3map2 game profile for MAP previews (default `quake3`) |
| `--game-path <dir>` | Game installation directory for MAP previews |
| `--gen-lods [N]` | Auto-generate N additional LOD levels (default 2) |
| `--gen-lod-ratios <r1,r2,...>` | Triangle-keep ratios per LOD |
| `--asset-root <dir>` | Add a texture search directory or `.pk3` file (repeatable) |
| `--shader-path <dir>` | Add a shader search directory or `.pk3` file (repeatable) |
| `--shader-depth <N>` | Max recursion depth for shader discovery (default 6) |
| `--info` | Print info and exit |
| `--json` | Print counts and frame-0, LOD-0 bounds as JSON with `info` |
| `--topology` | With `info`, report frame-0, LOD-0 open and non-manifold edges, winding conflicts, degenerate faces and T-junction edges |
| `--repair` | During static model conversion, stitch T-junctions in LOD 0 while preserving materials and interpolating UVs and normals |
| `--validate` | Run checks and exit non-zero on issues |
| `-v, --verbose` | Verbose output |
| `-q, --quiet` | Errors only |
| `-h, --help` | Show help |

## Supported formats

| Extension | Read | Write |
|-----------|------|-------|
| `.gltf` | ✓ | ✓ |
| `.glb` | ✓ | ✓ |
| `.md3` | ✓ | ✓ |
| `.iqm` | ✓ | ✓ |
| `.mdr` | ✓ (including compressed frames) | ✓ |
| `.ase` | ✓ | ✓ |
| `.3ds` | ✓ | ✓ |
| `.map` | ✓ (glTF/GLB preview via NetRadiant q3map2) | ✓ (brushes, patches, ASE detail and collision brushes) |

### MAP preview

```bash
modelconverter convert maps/prefab.map prefab.glb --q3map2 /path/to/q3map2 --map-game wop --game-path ~/dev/oss/worldofpadman
```

Use a NetRadiant q3map2 build with `-convert -format gltf`. The converter runs
only the BSP stage, so the preview includes brushes, tessellated patches and
`misc_model` geometry without VIS or baked lighting. Quake coordinates are
exported in map units using the glTF axis convention. `.gltf` output embeds
its buffer in JSON. The game installation, the map's asset directory and repeated `--asset-root`
directories provide textures, shaders and models. For small standalone
prefabs the BSP stage can retry with a temporary invisible room around
the origin. Compiler files go into a scratch directory beside the preview.

## Map sources

```bash
modelconverter convert forklift.glb wop/maps/forklift.map
modelconverter convert forklift.glb wop/maps/forklift.map --scale 80 --decimate 0.1
```

The exporter fits brushes and editable quadratic patches to the first
pose and base LOD. It bakes their textures from the original mesh and
saves geometry outside the fitted regions as reduced ASE detail. The
collision brushes approximate a sampled volume of the original mesh
with a fixed brush budget. Thin floors and steep walls can get fitted
collision prisms where the volume brushes leave gaps. Keep
the generated models, textures and shaders in the same game data root
as the MAP.

The hybrid export simplifies shared geometry together across UV seams and
preserves separate UVs and normals for each side. The triangle ratio is a
target. The simplifier can retain more faces to preserve topology and limit
shape error. The exporter also stitches T-junctions in the ASE detail. An
open edge can meet a fitted brush or patch. The repair leaves open contours
intact when they lack a matching chain of edges.
`--decimate 1` skips mesh reduction and still fits brushes and patches.
Thin geometry and openings can need manual cleanup in Radiant.

The output is a prefab you can import into an existing map in Radiant.
Use the game's `common/caulk` shader and include the generated
`textures/mc_<mapname>/` directory in the game's asset root. If the
output file is inside `maps/`, the texture directory is created next
to `maps/`. Otherwise it is created next to the output file.
When a base-color image can be resolved, the exporter reprojects it
onto the fitted regions and writes PNG atlases. Existing materials under
`textures/` can be referenced directly. The output is static and uses
base color only. Extracted PNG, JPEG and TGA textures are limited to
4096 pixels per side for the game renderer.

## Examples

```bash
# Batch convert all MD3s in a directory to GLB
for f in models/*.md3; do
  modelconverter -i "$f" -o "${f%.md3}.glb"
done

# Generate LODs for a weapon model
modelconverter -i weapon.glb -o weapon.md3 --gen-lods 2

# Decimate to 50% and export
modelconverter -i highpoly.glb -o lowpoly.md3 --decimate 0.5
```
