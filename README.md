# SMLibStep

**中文** | [English](README.en.md)

基于 [NVIDIA SMLib (usd-brep)](https://github.com/NVIDIA-Omniverse/usd-brep) 的 **STEP（ISO 10303-21 / Part 42）导入/导出库**，附带基于 **Raven + VulkanSceneGraph (VSG)** 的 STEP 预览器。

- **库**：`smlib_step`（`SMLibStep`，默认构建静态库，也可构建动态库；依赖 `SMLib`、`SM_API`）
- **预览器**：`SMLibStepViewer`，支持模型树、中英文界面、标准视图和多种显示选项
- **测试**：基于 doctest 的单元测试与 STEP 模型回归测试

## 预览器

![SMLibStep Viewer 中文界面：等轴测视图](docs/images/viewer_zh_iso.png)

![SMLibStep Viewer 中文界面：前视图](docs/images/viewer_zh_front.png)

## 功能

- 解析 STEP Part 21 / Part 42：B-Rep 实体、壳、面、边、曲面、裁剪曲线、自由曲线和自由点。
- 支持读取 AP214 / AP242 常见的 `MANIFOLD_SOLID_BREP`、`BREP_WITH_VOIDS`、`SHELL_BASED_SURFACE_MODEL`、`ADVANCED_FACE`、`TRIMMED_CURVE` 等实体。
- 保留 STEP 颜色（实体 / 面 / 曲线 / 点）及装配层级信息。
- 支持单位换算（默认毫米）、可选几何修复和 UV 裁剪曲线重建。
- 支持将 `SmBrep` 导出为 STEP 文本或文件。
- 预览器可展示模型树、各节点三角面数、导入耗时和统计信息，并高亮选中的 B-Rep。

## 环境要求

- 跨平台 CMake 项目，当前主要在 Windows 上开发
- CMake ≥ 3.20、Ninja
- 支持 C++17 的编译器
- 运行预览器需要支持 Vulkan 的显卡与驱动

当前预设为 Windows 上的 `clang-cl` + vcpkg 配置（清单依赖：`doctest`、`vsg`、`raven`），其他平台可使用自己的 CMake 工具链。首次配置时会自动获取 `NVIDIA-Omniverse/usd-brep` 的固定提交，需要能访问 GitHub。

## 构建

### 库（静态 / 动态）

```powershell
# 静态库（默认）
cmake --preset relwithdebinfo
cmake --build --preset relwithdebinfo

# 动态库
cmake --preset relwithdebinfo -DBUILD_SHARED_LIBS=ON
cmake --build --preset relwithdebinfo
```

### 预览器

默认随项目一起构建，运行：

```powershell
.\build\bin\SMLibStepViewer.exe "model.stp"
```

### 测试

```powershell
ctest --preset relwithdebinfo --output-on-failure
```

常用 CMake 选项：

| 选项 | 默认值 | 说明 |
| --- | --- | --- |
| `BUILD_SHARED_LIBS` | `OFF` | `OFF` 构建静态库，`ON` 构建动态库 |
| `SMLIB_STEP_BUILD_TESTS` | `ON` | 构建 doctest 测试 |
| `SMLIB_STEP_BUILD_VIEWER` | `ON` | 构建 Raven + VSG 预览器 |
| `SMLIB_STEP_PARTS_DIR` | 空 | 可选的本地 `step.parts` 模型目录，存在时启用全量测试 |
| `SMLIB_STEP_PARTS_SHARDS` | `8` | `step.parts` 测试的并行分片数 |

## 预览器操作

- **工具栏**：打开 STEP / 清空 / 等轴测 / 前视 / 顶视 / 右视 / 适配 / 线框 / 网格 / 主题 / 语言切换
- **鼠标**：左键拖动旋转，右键或中键拖动平移，滚轮缩放
- **键盘**：`F` 适配，`1` 等轴测，`2` 前视，`3` 顶视，`4` 右视
- **模型树**：点击节点可高亮对应几何并查看节点信息
- **环境变量**：`SMLIB_VIEWER_SMOKE_FRAMES=N`，渲染 N 帧后退出并向标准输出打印加载统计

## 在代码中使用

公共头文件：`include/smlib_step/smlib_step.h`

### 导入 STEP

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

    // res.breps、res.appearances、res.free_curves、res.free_points 等
    for (SmBrep* brep : res.breps)
        delete brep;
    for (auto& fc : res.free_curves)
        delete fc.curve;

    return 0;
}
```

### 导出 STEP

```cpp
smlib_step::ExportOptions opts;
opts.name = "model";
opts.unit = smlib_step::LengthUnit::Millimetre;

smlib_step::ExportResult res =
    smlib_step::WriteStepFile(brep, "out.stp", opts, ctx);
```

也可以使用 `ReadStepString` / `WriteStepString` 进行内存中的 STEP 文本读写。返回的每个 `SmBrep*` 和每个 `FreeCurve::curve` 都由调用方负责 `delete`；`context == nullptr` 时使用 `SmApiGetOrCreateContext()`。

## 集成到其他项目

外部项目直接使用 CMake 自带的 `FetchContent` 即可，不需要安装或配置 CPM；`usd-brep` 由 SMLibStep 自身的 CMake 自动处理。

```cmake
# 只构建库，跳过测试和预览器
set(SMLIB_STEP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(SMLIB_STEP_BUILD_VIEWER OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    SMLibStep
    GIT_REPOSITORY https://github.com/xiaodaxia-2008/SMLibStep.git
    GIT_TAG        main   # 建议固定为 tag 或 commit
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(SMLibStep)

add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE SMLibStep)
```

调用方直接包含公共头文件并链接 `SMLibStep` 目标即可：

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

注意事项：

- 必须在 `FetchContent_MakeAvailable` 之前设置 `SMLIB_STEP_BUILD_TESTS=OFF` 和 `SMLIB_STEP_BUILD_VIEWER=OFF`。
- 默认构建静态库；如需动态库，在调用方配置时加上 `-DBUILD_SHARED_LIBS=ON`。在 Windows 上，动态库 `SMLibStep.dll`、`SMLib.dll`、`SM_API.dll` 运行时需与可执行文件同目录或在 `PATH` 中。
- 使用库前先调用一次 `SmApiCreateContext()`，再通过 `SmApiGetOrCreateContext()` 获取 `SmContext*`。
- 单独使用库不需要 Vulkan，也不需要 `doctest`、`vsg`、`raven`。

## 测试

| 目标 | 说明 |
| --- | --- |
| `test_p21` | Part 21 HEADER、单位、颜色、装配链接解析 |
| `test_primitives` | Box / Cylinder / Cone / Sphere / Torus 导出再导入往返测试 |
| `test_step_models` | 遍历 `STEP_MODELS_DIR` 中的本地 STEP 模型，检查导入、导出与三角化 |
| `test_step_parts` | 可选的 `step.parts` 全量测试（由 `SMLIB_STEP_PARTS_DIR` 启用） |

## 目录结构

```
include/smlib_step/smlib_step.h   公共 API
src/                               Part 21 解析、几何导入/导出
viewer/                            Raven + VSG STEP 预览器
tests/                             doctest 测试
docs/images/                     README 截图
```

## 许可

源文件使用 `SPDX-License-Identifier: Apache-2.0`。第三方依赖（如 usd-brep、vcpkg 依赖）遵循各自的许可证。
