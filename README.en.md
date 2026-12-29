# SMLibStep

[中文](README.md) | **English**

A **STEP (ISO 10303-21 / Part 42) import/export library** built on [NVIDIA SMLib (usd-brep)](https://github.com/NVIDIA-Omniverse/usd-brep), with a STEP viewer built on **Raven + VulkanSceneGraph (VSG)**.

- **Library**: `smlib_step` (static library `SMLibStep`, depending on the shared `SMLib` and `SM_API` libraries)
- **Viewer**: `SMLibStepViewer`, with a model tree, Chinese/English UI, standard views, and display options
- **Tests**: doctest-based unit tests and STEP model regression tests

## Viewer

![SMLibStep Viewer — English UI, isometric view](docs/images/viewer_en_iso.png)

![SMLibStep Viewer — English UI, front view](docs/images/viewer_en_front.png)

## Features

- Parses STEP Part 21 / Part 42: B-Rep bodies, shells, faces, edges, surfaces, trim curves, free curves, and free points.
- Reads common AP214 / AP242 entities such as `MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `SHELL_BASED_SURFACE_MODEL`, `ADVANCED_FACE`, and `TRIMMED_CURVE`.
- Preserves STEP colors (body / face / curve / point) and assembly hierarchy information.
- Supports unit conversion (millimetres by default), optional geometry healing, and UV trim curve rebuilding.
- Exports an `SmBrep` as STEP text or a STEP file.
- The viewer shows the model tree, per-node triangle counts, import timing, and statistics, and highlights the selected B-Rep.

## Requirements

- Windows x64
- CMake ≥ 3.20, Ninja
- A C++17 compiler (the presets use `clang-cl`; MSVC is also supported)
- A Vulkan-capable GPU and driver to run the viewer

Building the tests and viewer requires vcpkg (manifest dependencies: `doctest`, `vsg`, `raven`). The first configure fetches a pinned commit of `NVIDIA-Omniverse/usd-brep`, so GitHub access is required.

## Build

```powershell
# Configure (presets: relwithdebinfo / release / default)
cmake --preset relwithdebinfo

# Build the library, tests, and viewer
cmake --build --preset relwithdebinfo

# Run the tests
ctest --preset relwithdebinfo --output-on-failure
```

Build outputs:

- `build/bin/SMLibStepViewer.exe`
- `build/bin/SMLib.dll`, `build/bin/SM_API.dll`
- `build/bin/test_p21.exe`, `build/bin/test_primitives.exe`, `build/bin/test_step_models.exe`
- `build/lib/SMLibStep.lib`

Common CMake options:

| Option | Default | Description |
| --- | --- | --- |
| `SMLIB_STEP_BUILD_TESTS` | `ON` | Build the doctest test suite |
| `SMLIB_STEP_BUILD_VIEWER` | `ON` | Build the Raven + VSG viewer |
| `SMLIB_STEP_PARTS_DIR` | empty | Optional local `step.parts` model directory; enables the full test when present |
| `SMLIB_STEP_PARTS_SHARDS` | `8` | Number of parallel shards for the `step.parts` test |

## Run the viewer

```powershell
.\build\bin\SMLibStepViewer.exe "model.stp"
```

- **Toolbar**: Open STEP / Clear / Iso / Front / Top / Right / Fit / Wireframe / Grid / Theme / language toggle
- **Mouse**: left-drag to orbit, right- or middle-drag to pan, wheel to zoom
- **Keyboard**: `F` fit, `1` isometric, `2` front, `3` top, `4` right
- **Model tree**: click a node to highlight the corresponding geometry and view node details
- **Environment variable**: `SMLIB_VIEWER_SMOKE_FRAMES=N` renders N frames, exits, and prints load statistics to stdout

## Using the library in code

Public header: `include/smlib_step/smlib_step.h`

### Import STEP

```cpp
#include <smlib_step/smlib_step.h>

#include <SmApiGeneral.h>
#include <SmBrep.h>

int main()
{
    SmApiCreateContext();
    SmContext* ctx = SmApiGetOrCreateContext();

    smlib_step::ImportOptions opts;
    opts.target_unit = smlib_step::LengthUnit::Millimetre;
    opts.heal = true;
    opts.rebuild_uv_trim_curves = true;

    smlib_step::ImportResult res = smlib_step::ReadStepFile("model.stp", opts, ctx);
    if (!res.ok)
    {
        return 1;
    }

    // res.breps, res.appearances, res.free_curves, res.free_points, ...
    for (SmBrep* brep : res.breps)
        delete brep;
    for (auto& fc : res.free_curves)
        delete fc.curve;

    return 0;
}
```

### Export STEP

```cpp
smlib_step::ExportOptions opts;
opts.name = "model";
opts.unit = smlib_step::LengthUnit::Millimetre;

smlib_step::ExportResult res =
    smlib_step::WriteStepFile(brep, "out.stp", opts, ctx);
```

Use `ReadStepString` / `WriteStepString` to read or write STEP text in memory. The caller owns and must `delete` every returned `SmBrep*` and every `FreeCurve::curve`; when `context == nullptr`, `SmApiGetOrCreateContext()` is used.

## Integrating into another project

External projects can use CMake's built-in `FetchContent` directly. No CPM installation or configuration is needed: SMLibStep's own CMake handles `usd-brep` automatically.

```cmake
# Build only the library; skip the tests and viewer
set(SMLIB_STEP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(SMLIB_STEP_BUILD_VIEWER OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    SMLibStep
    GIT_REPOSITORY https://github.com/xiaodaxia-2008/SMLibStep.git
    GIT_TAG        main   # pin to a tag or commit for reproducible builds
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(SMLibStep)

add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE SMLibStep)
```

Include the public headers and link the `SMLibStep` target:

```cpp
#include <smlib_step/smlib_step.h>
#include <SmApiGeneral.h>
#include <SmBrep.h>
```

```powershell
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
.\build\my_app.exe "model.stp"
```

Notes:

- Set `SMLIB_STEP_BUILD_TESTS=OFF` and `SMLIB_STEP_BUILD_VIEWER=OFF` before `FetchContent_MakeAvailable`.
- `SMLibStep` is a static library linked into the consumer executable. On Windows, `SMLib.dll` and `SM_API.dll` are generated in `<build>/bin/` and must be next to the executable or on `PATH` at runtime.
- Call `SmApiCreateContext()` once before using the library, then obtain `SmContext*` with `SmApiGetOrCreateContext()`.
- Using the library does not require Vulkan, `doctest`, `vsg`, or `raven`.

## Tests

| Target | Description |
| --- | --- |
| `test_p21` | Part 21 HEADER, units, colors, and assembly link parsing |
| `test_primitives` | Box / Cylinder / Cone / Sphere / Torus export/import round trips |
| `test_step_models` | Imports, exports, and tessellates the local STEP models in `STEP_MODELS_DIR` |
| `test_step_parts` | Optional full `step.parts` test, enabled by `SMLIB_STEP_PARTS_DIR` |

## Project layout

```
include/smlib_step/smlib_step.h   Public API
src/                               Part 21 parsing, geometry import/export
viewer/                            Raven + VSG STEP viewer
tests/                             doctest tests
docs/images/                     README screenshots
```

## License

Source files use `SPDX-License-Identifier: Apache-2.0`. Third-party dependencies (such as usd-brep and vcpkg dependencies) remain under their own licenses.
