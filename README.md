# ILPointCloudLib (C11)

Open-source, clean-room **C11** drop-in reimplementation of `ILPointCloudLib.dll` — the point-cloud I/O library used by Unreal Engine 3 (build 576) editors and [Bear](https://github.com/5hif7y/Bear) to read and query `"IL Point Cloud"` v1 (`.pc`) files.

## Features

- **Pure C11** (`-std=c11` / MSVC `/std:c11`) with zero external dependencies and no C++ runtime (`MSVCP*.dll`) dependency.
- **Drop-in Windows x86 & x64 DLL ABI compatibility**: exports all 8 functions at their exact ordinals (`1`–`8`) and symbol names via `src/ILPointCloudLib.def`, including MSVC `__thiscall`-compatible vtables for `ILPointCloud` and `ILPointCloudInStream`.
- **Binary `.pc` v1 format**:
  - 176-byte fixed header (`version = 1`, `"IL Point Cloud\0"`, `pointType = 7`, `numPoints`, `pointSize`, `attributeCount`).
  - `attributeCount × 40`-byte attribute table (`"values\0"`, `valueCount`).
  - `numPoints × (32 + 4 * valueCount)`-byte point records (`position[3]`, `index`, `normal[3]`, `size`, `values[size]`).

## Exported Symbols

| Ordinal | Symbol | Signature |
| --- | --- | --- |
| 1 | `?ILCreatePointCloud@@YAPAVILPointCloud@@PBD@Z` | `ILPointCloud* ILCreatePointCloud(const char* filename)` |
| 2 | `?ILCreatePointCloudInStream@@YAPAVILPointCloudInStream@@PBD@Z` | `ILPointCloudInStream* ILCreatePointCloudInStream(const char* filename)` |
| 3 | `ILCreateCloud` | `ILPointCloud* ILCreateCloud(const char* filename)` |
| 4 | `ILDestroyCloud` | `void ILDestroyCloud(ILPointCloud* cloud)` |
| 5 | `ILGetFilteredPointValue` | `uint8_t ILGetFilteredPointValue(ILPointCloud* cloud, const float* pos, const float* normal, float radius, float maxNormalDev, float filterParam, float* outValues)` |
| 6 | `ILGetNearestPointValue` | `uint8_t ILGetNearestPointValue(ILPointCloud* cloud, const float* pos, const float* normal, float maxDist, float maxNormalDev, float* outValues)` |
| 7 | `ILGetPointValueSize` | `int ILGetPointValueSize(ILPointCloud* cloud)` |
| 8 | `ILIsValidCloud` | `uint8_t ILIsValidCloud(ILPointCloud* cloud)` |

## Building & Testing (Windows / MSVC)

```powershell
.\scripts\build.ps1
```

This builds:
- `build/x86/ILPointCloudLib.dll` (+ `.lib`) — 32-bit DLL for x86 UE3 editors (e.g. CrimeCraft).
- `build/x64/ILPointCloudLib.dll` (+ `.lib`) — 64-bit DLL for x64 tools.
- Runs the C11 test suite against both x86 and x64 builds.

## License

Dual-licensed under MIT and Apache-2.0.
