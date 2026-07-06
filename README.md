# CGAL OBJ Voxelizer

![Voxelized city model cover render](docs/images/example2.png)

Small C++/CGAL project for turning a building `.obj` mesh into a voxelized cube mesh, useful for rendering a computational-geometry/BIM cover image.

The executable reads an OBJ surface mesh, builds a voxel grid over its bounding box, and writes occupied voxels as cubes in a new OBJ file.

## Features

- OBJ voxelisation with CGAL
- Surface and solid voxelisation modes
- Half-model comparison: original mesh on one side, voxels on the other
- Gradual transition band between original and voxelized geometry
- MeshLab-ready colored PLY output
- Separate OBJ layers for original and voxelized halves
- Selectable height-based color palettes

## Dependencies

- CMake 3.20+
- A C++17 compiler
- CGAL

On Windows with vcpkg:

```powershell
vcpkg install cgal:x64-windows
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:\path\to\vcpkg\scripts\buildsystems\vcpkg.cmake
cmake --build build --config Release
```

On Linux:

```bash
sudo apt install libcgal-dev cmake g++
cmake -S . -B build
cmake --build build -j
```

## Usage

The repository includes two sample OBJ files:

```text
sample_data/arc_de_triomphe.obj
sample_data/vienna.obj
```

Your current project contains `Wellness_center_sama.obj`, so after building you can run the ready-made CMake target:

```bash
cmake --build cmake-build-debug --target voxelize_wellness_center
```

To voxelize half of the model and keep the other half as the original mesh:

```bash
cmake --build cmake-build-debug --target voxelize_wellness_center_half
```

To generate MeshLab-friendly cover assets with split OBJ layers and colored PLY voxels:

```bash
cmake --build cmake-build-debug --target voxelize_wellness_center_cover
```

That writes:

```text
output/wellness_center_voxels.obj
output/wellness_center_voxels_half.obj
output/wellness_center_cover.obj
output/wellness_center_cover_colored_voxels.ply
output/wellness_center_cover_voxel_layer.obj
output/wellness_center_cover_original_layer.obj
```

If you are using CLion with WSL, select the `voxelize_wellness_center` target and build it. The built executable is Linux-style, so run `./cmake-build-debug/voxelize_obj`, not `.\cmake-build-debug\voxelize_obj.exe`.

Surface voxelization, good for a cover-page visual even if the OBJ is not watertight:

```bash
./cmake-build-debug/voxelize_obj MyBuilding.obj output/my_building_voxels.obj --voxel-size 2.0 --mode surface
```

You can also use explicit input/output flags:

```bash
./cmake-build-debug/voxelize_obj --input MyBuilding.obj --output output/my_building_voxels.obj --voxel-size 2.0 --mode surface
```

Solid voxelization, only reliable for closed/watertight meshes:

```bash
./cmake-build-debug/voxelize_obj --input MyBuilding.obj --output output/my_building_solid_voxels.obj --voxel-size 2.0 --mode solid
```

## Sample Commands

Arc de Triomphe, gradual voxelisation with a warm palette:

```bash
./cmake-build-debug/voxelize_obj --input sample_data/arc_de_triomphe.obj --output output/arc_de_triomphe_cover.obj --voxel-size 4.0 --mode surface --half x-max --cover-mode --transition-width 50.0 --palette sunset
```

Arc de Triomphe, dramatic dark-to-hot palette:

```bash
./cmake-build-debug/voxelize_obj --input sample_data/arc_de_triomphe.obj --output output/arc_de_triomphe_inferno.obj --voxel-size 4.0 --mode surface --half x-max --cover-mode --transition-width 50.0 --palette inferno
```

Vienna city model, coarser voxels with a data-visualization palette:

```bash
./cmake-build-debug/voxelize_obj --input sample_data/vienna.obj --output output/vienna_cover.obj --voxel-size 80.0 --mode surface --half x-max --cover-mode --transition-width 400.0 --palette viridis --max-cells 50000000
```

Vienna city model, clean technical blue-white palette:

```bash
./cmake-build-debug/voxelize_obj --input sample_data/vienna.obj --output output/vienna_ice.obj --voxel-size 100.0 --mode surface --half y-max --cover-mode --transition-width 600.0 --palette ice --max-cells 50000000
```

Optional flags:

```text
--input <path>            Input OBJ path. Can also be the first positional argument.
--output <path>           Output OBJ path. Can also be the second positional argument.
--voxel-size <number>     Edge length of each voxel in model units.
--mode surface|solid      Surface marks voxels close to triangles; solid fills interior.
--half <selector>         Keep one half: x-min, x-max, y-min, y-max, z-min, z-max.
--include-other-half      Also write the opposite half as regular non-voxelized mesh.
--write-colored-ply       Write a MeshLab-friendly colored PLY beside the OBJ.
--ply-output <path>       Explicit colored PLY output path.
--write-split-objs        Write separate OBJ files for voxel and original halves.
--cover-mode              Preset: split OBJs + colored PLY + other half mesh.
--transition-width <n>    Gradual mixed band width around the split plane.
--palette <name>          Voxel PLY colors: cyan, viridis, inferno, sunset, ice, heat, grayscale.
--padding <number>        Empty border around the mesh, in voxel units. Default: 1.
--max-cells <number>      Safety cap for grid cells. Default: 12000000.
```

Example:

```bash
./cmake-build-debug/voxelize_obj Wellness_center_sama.obj output/cover_voxels.obj --voxel-size 2.0 --mode surface
```

Half-model example:

```bash
./cmake-build-debug/voxelize_obj Wellness_center_sama.obj output/cover_voxels_half.obj --voxel-size 2.0 --mode surface --half x-max --include-other-half
```

Same command with named paths:

```bash
./cmake-build-debug/voxelize_obj --input Wellness_center_sama.obj --output output/cover_voxels_half.obj --voxel-size 2.0 --mode surface --half x-max --include-other-half
```

MeshLab cover asset command:

```bash
./cmake-build-debug/voxelize_obj --input Wellness_center_sama.obj --output output/cover.obj --voxel-size 2.0 --mode surface --half x-max --cover-mode
```

Gradual voxelisation transition:

```bash
./cmake-build-debug/voxelize_obj --input Wellness_center_sama.obj --output output/cover_gradual.obj --voxel-size 80.0 --mode surface --half x-max --cover-mode --transition-width 400.0 --palette viridis
```

`--transition-width` is in the same units as the OBJ. A good starting point is 4-8 times your voxel size:

```text
voxel size 60  -> transition width 240-480
voxel size 80  -> transition width 320-640
voxel size 120 -> transition width 480-960
```

Palette options:

```text
cyan       blue/cyan/yellow, close to the current look
viridis    purple/teal/yellow, readable and academic-looking
inferno    black/red/yellow, dramatic on a dark background
sunset     purple/red/gold, warmer cover-page look
ice        navy/cyan/white, clean technical look
heat       dark red/orange/yellow, strong height emphasis
grayscale  neutral, useful if the original mesh is colored separately
```

This writes:

```text
output/cover.obj
output/cover_colored_voxels.ply
output/cover_voxel_layer.obj
output/cover_original_layer.obj
```

In MeshLab, import `cover_original_layer.obj` and `cover_colored_voxels.ply` as separate layers. The PLY has per-vertex height colors, which MeshLab displays better than OBJ materials.

This creates one OBJ with two named objects:

```text
original_other_half_x-min
voxelized_half_x-max
```

For a cover image, try a slightly larger voxel size, orthographic camera, ambient occlusion, a dark background, and the original half displayed as a light wireframe.
