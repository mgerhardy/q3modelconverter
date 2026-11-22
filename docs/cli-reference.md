# CLI Reference

## Usage

```
modelconverter [options] -i <input> -o <output>
modelconverter --info -i <file>
modelconverter --validate -i <file>
modelconverter --player -i <dir> -o <output>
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
| `--decimate <R>` | QEM decimation keeping R×100% of triangles |
| `--map-scale <N>` | Map units per input unit. Defaults to 64 for glTF/GLB and 1 for other inputs |
| `--gen-lods [N]` | Auto-generate N additional LOD levels (default 2) |
| `--gen-lod-ratios <r1,r2,...>` | Triangle-keep ratios per LOD |
| `--asset-root <dir>` | Add a texture search directory or `.pk3` file (repeatable) |
| `--shader-path <dir>` | Add a shader search directory or `.pk3` file (repeatable) |
| `--shader-depth <N>` | Max recursion depth for shader discovery (default 6) |
| `--info` | Print info and exit |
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
| `.map` | | ✓ (Quake 3 brush primitives) |

## Map sources

```bash
modelconverter convert forklift.glb forklift.map
modelconverter convert forklift.glb forklift.map --map-scale 80 --decimate 0.003
```

The exporter fits the first pose and base LOD. A closed convex component
with a small set of planes can become a solid brush. Adjacent planar
faces can share a convex outline and form a detail brush with caulk
on its back and edges. Fitted curved regions become editable quadratic
`patchDef2` surfaces. The fitter targets roughly 1,100 working triangles
on dense meshes. `--decimate` controls that fitting mesh density.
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
base color only.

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
