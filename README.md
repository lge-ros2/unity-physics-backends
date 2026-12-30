# unity-physics-backends

Native physics backends for Unity's GameObject physics, built on the Physics Backend Plugin API (`IUnityPhysicsBackendSystem`, Unity 6.7+). `Rigidbody`, `ArticulationBody`, and `Collider` stay as they are; only the engine underneath changes.

[![Unity](https://img.shields.io/badge/Unity-6.7-black.svg?style=flat&logo=unity)](https://unity.com/) [![C++17](https://img.shields.io/badge/C++-17-blue.svg?style=flat&logo=cplusplus)](https://isocpp.org/) [![C#](https://img.shields.io/badge/C%23-Unity%20package-239120.svg?style=flat&logo=csharp)](https://learn.microsoft.com/dotnet/csharp/) [![CMake](https://img.shields.io/badge/CMake-3.10+-064F8C.svg?style=flat&logo=cmake)](https://cmake.org/) [![PhysX](https://img.shields.io/badge/PhysX-5.6.1-76B900.svg?style=flat&logo=nvidia)](https://github.com/NVIDIA-Omniverse/PhysX) [![Platform](https://img.shields.io/badge/Platform-Linux%20%7C%20Windows-lightgrey.svg?style=flat)](#install) [![License](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE) [![Build](https://github.com/lge-ros2/unity-physics-backends/actions/workflows/build.yml/badge.svg)](https://github.com/lge-ros2/unity-physics-backends/actions/workflows/build.yml)

Status: **0.4.2**. The `PhysX 5` backend simulates rigid bodies, colliders (primitives, convex/triangle meshes, heightfields), joints, articulations with drives, scene queries and collision/trigger events on PhysX 5.6.1 (CPU). It is the default physics engine of [CLOiSim](https://github.com/lge-ros2/cloisim). See [Limitations](#limitations).

## Layout

| Path | Contents |
|---|---|
| `native/` | C++ backend (CMake). Output: `libPhysX5Backend.so` (Linux) / `PhysX5Backend.dll` (Windows) |
| `packages/com.lge-ros2.physics-backend.physx5/` | UPM package: runtime info API, editor installer, backend switch menu, build selector |
| `tests/BackendTestProject/` | Minimal Unity project that references the package via `file:` |

## Install

Unity 6000.7.1f1 or newer, Linux / Windows x86_64 editor and Standalone player. Unity 6.7 shifted the backend command IDs, so `upm/v0.3.0` and earlier only work on Unity 6.6.

Add to `Packages/manifest.json`:

```json
"com.lge-ros2.physics-backend.physx5": "https://github.com/lge-ros2/unity-physics-backends.git?path=/packages/com.lge-ros2.physics-backend.physx5#upm/v0.4.2"
```

On first load the editor installer copies the native libraries into `Assets/Plugins/PhysX5Backend/linux/` and `.../windows/` (both, so either editor can build a player for the other OS) and logs a warning asking for an editor restart. Restart once so the library is loaded; until then Unity falls back to the null backend and nothing is simulated. Add `Assets/Plugins/PhysX5Backend/` to your `.gitignore`.

The installer runs again whenever the package changes and only replaces a library whose SHA-256 differs (`VERSION` file next to it). A batch build on a fresh clone has no editor start before it, so run `-executeMethod Lge.PhysicsBackend.PhysX5.Editor.NativePluginInstaller.Reinstall` first.

A backend inside a UPM package is not selectable by Unity (known issue), which is why the installer copies it into `Assets/Plugins`.

## Switch backend

Unity keeps one selection, `m_CurrentBackendId` in `ProjectSettings/DynamicsManager.asset`. Two UIs write it:

| UI | What it offers |
|---|---|
| `Project Settings > Physics > GameObject SDK` | Unity's own dropdown of every registered integration |
| `Tools/Physics Backend/...` (this package) | Same setting, plus a check mark on the current backend, a restart prompt and the extra items below |

Restart the editor after switching either way; the backend is selected at startup.

| Menu item | Backend | Id |
|---|---|---|
| `PhysX 4 (Built-in)` | Unity's built-in PhysX 4.1 integration (`PhysX` in the dropdown) | `4072204805` |
| `PhysX 5` | This package (disabled until the library is loaded) | `0x4C504835` |
| `PhysX 4 Ref (dev)` | The same glue built against PhysX 4.1, see below. Not shipped; disabled unless copied in manually | `0x4C505834` |
| `Log Backend Info` | Logs every registered integration and the current one | |
| `Reinstall Native Plugin` | Copies the libraries again (e.g. after `Assets/Plugins/PhysX5Backend/` was deleted) | |
| `Restart Editor` | Reopens the project to load a new library or selection | |

Player builds use the selection in `DynamicsManager.asset`; `-physicsBackend physx4|physx5` overrides it for a batch build. When the final selection is not PhysX 5 the native library is excluded from the player and restored afterwards.

At runtime `Lge.PhysicsBackend.PhysX5.PhysicsBackendInfo.IsActive` tells whether PhysX 5 is running; `Physics.GetCurrentIntegrationInfo().isFallback` is true when the selected backend failed to load.

## Limitations

- Unity does not forward `Physics.IgnoreCollision` pairs to custom backends (the ignore ids are always 0). As a replacement, links of one articulation never collide with each other, and `PhysX5Native.ShareCollisionGroup` extends that to another articulation (see [Side channel](#side-channel)); `IgnoreCollision` between other colliders has no effect. The layer collision matrix works.
- Wheel-type joints (1-DOF `SphericalJoint`) report continuous positions that accumulate past ±π instead of wrapping; drive targets use the same continuous scale.
- PhysX 5 has patch friction only and no adaptive force: other `frictionType` values and `enableAdaptiveForce` are ignored. Improved patch friction has no switch in 5.x.
- The PhysX dispatcher uses Unity's requested worker count, bounded by available logical CPUs (Linux thread or Windows process affinity, otherwise hardware concurrency).
- Not implemented yet: accumulated force/torque getters, contact modification callbacks, mesh cooking parameters.
- The Windows library is built and released by CI but has not been run in a Windows editor yet.

## Build native library

PhysX 5 requires CMake 3.19 or later. The build compiles a corrected copy of the 5.6.1 PCM reducer in the build directory so its candidate storage covers the full SDK contact buffer. The submodule remains unchanged. When upgrading PhysX, review `native/cmake/PhysX5Contacts.cmake`. Rebuild old prebuilt SDK libraries from source; `PHYSX_PREBUILT_LIB_DIR` must include the generated `pcm-full-capacity.stamp`.

PhysX is linked statically from a git submodule (CPU only). The first build compiles it and takes a few minutes.

```bash
git submodule update --init --depth 1 native/third_party/PhysX5
cmake -S native -B native/build
cmake --build native/build
cmake --install native/build   # -> packages/.../Plugins~/linux/
native/scripts/sync-unity-headers.sh --check   # compare vendored Unity headers with the installed editor
```

On Windows (Visual Studio 2022, static CRT; the PhysX 4.1 reference backend is Linux only):

```bat
git submodule update --init --depth 1 native/third_party/PhysX5
cmake -S native -B native/build -G "Visual Studio 17 2022" -A x64
cmake --build native/build --config Release
cmake --install native/build --config Release   # -> packages/.../Plugins~/windows/
```

`.github/workflows/build.yml` builds both flavors. The built libraries are not committed to `main`: a `v*` tag (matching `package.json` `version`, with a `## [x.y.z]` section in the package CHANGELOG.md that becomes the release notes) makes CI attach them to a GitHub release and add them to a commit tagged `upm/v*`, which is what the UPM git URL points to. Local `cmake --install` still copies the library into the package folder (ignored by git), so a `file:` reference works for development.

Set `-DPHYSX5_DEV_INSTALL_DIR=<project>/Assets/Plugins/PhysX5Backend/linux` to install straight into a Unity project. Restart the editor after replacing the library.

### PhysX 4.1 reference backend (development only)

`PhysX 4 Ref` builds the same backend code against PhysX 4.1 so the glue can be checked against Unity's built-in PhysX 4 before comparing with PhysX 5. It is not shipped in the package.

```bash
git submodule update --init --depth 1 --checkout native/third_party/PhysX4   # large (~800 MB)
cmake -S native -B native/build-ref -DPHYSX_SDK=4
cmake --build native/build-ref        # -> libPhysX4RefBackend.so
```

Copy it to a Unity project's `Assets/Plugins/` (Editor Linux x86_64, preload) and select `PhysX 4 Ref` under Project Settings > Physics > GameObject SDK. Trace with `PHYSX4REF_BACKEND_TRACE=1`.

Known issues of the reference build: in the Unity editor it can corrupt the heap (`free(): invalid next size` when an articulation is removed from the scene), which the native tests, also under the sanitizers, do not reproduce; and a reset that teleports an articulation while it stays in contact does not give history independent results. Do not take its results for granted.

### Native tests

```bash
cmake -S native -B native/build-test -DBUILD_TESTS=ON
cmake --build native/build-test
ctest --test-dir native/build-test --output-on-failure
```

The tests load the backend with `dlopen` and drive it through the Unity command entry point (Linux only). Some suites run a second time with `PHYSX_BACKEND_THREADS=0`. Add `-DPHYSX_SDK=4` for the reference backend, and `-DBACKEND_SANITIZE=address,undefined` for a sanitizer build of the backend, the PhysX 5 PCM reducer and the tests (diagnostics only, never install it).

Run `./native/scripts/test-mesh-contacts.sh` on Linux to repeat `mesh_test` under ASan and UBSan ten times each with zero and four dispatcher workers. It tests 64-, 65-, 96- and 120-sided convex prisms against boxes in both static/dynamic roles and against another prism. The same cases run in the normal PhysX 5 test suite.

## Trace and diagnostics

Start the editor (or player) with `PHYSX5_BACKEND_TRACE=1` to log every backend command with its name, target handles and, for known `Set*`/`Create*` commands, its input values. The name tables are generated from the vendored Unity headers by `native/scripts/gen-command-names.py`.

Set `BACKEND_DIAG=1`, or create an empty file named `BACKEND_DIAG` in the working directory (the project root for the editor), to log articulation diagnostics: overlapping link pairs the filter lets collide and joint position series. It is verbose; remove it afterwards.

For only the `[art-summary]` lines, set `BACKEND_DIAG=summary` or create an empty `BACKEND_DIAG_SUMMARY` file in the working directory before loading models. Remove the file when done. The mode is checked every 100 outer steps. Each in-scene articulation logs once after its link count stays unchanged for 30 outer steps. The index is its scene enumeration index, not a model ID.

The summary counts unlocked joint axes, movable depth, branching nodes, multi-axis joints and limited axes. Zero-DOF edges merge adjacent masses for the largest adjacent group mass ratio. Inertia is the range of individual links' principal moments, not effective joint inertia. Angular and linear stiffness/damping maxima are independent raw configured gains across active axes, not normalized across drive types. `stepSeconds` is the actual inner step; `iterations` reports current settings without changing them.

`PHYSX_BACKEND_THREADS=<n>` overrides Unity's request, subject to the same CPU limit. `0` runs every PhysX task on the simulating thread. Each effective override count is logged at info level once per process. Invalid unsigned decimal values log a warning and fall back to Unity's request.

`PHYSX_BACKEND_SOLVER_RESIDUAL=0` creates scenes without solver residual reporting (on by default; PhysX can only set it when a scene is created), which turns off the residual entry points of the side channel.

[docs/physics-settings-mapping.md](docs/physics-settings-mapping.md) lists how each Physics setting reaches PhysX.

## Side channel

PhysX features the Unity physics API does not forward are reached through C entry points (`PhysicsBackend_*`, version from `PhysicsBackend_GetSideChannelVersion`) that name a backend object by the Unity EntityId of its Collider, Rigidbody or ArticulationBody. Use them from C# through `Lge.PhysicsBackend.PhysX5.PhysX5Native`, which does nothing (returns `Unavailable`) unless PhysX 5 is the active backend. Call from the main thread between simulation steps.

| Version | Entry point | `PhysX5Native` |
|---|---|---|
| 1 | `PhysicsBackend_FindObject(id)`: shape, link, body or none | `FindObject(obj)` |
| 2 | `PhysicsBackend_ShareCollisionGroup(link, withLink)`: the articulation of `link` joins the collision group of the one of `withLink`, so none of their links collide (kept across rebuilds, until destroyed) | `ShareCollisionGroup(body, with)` |
| 3 | `PhysicsBackend_GetSceneSolverResidual(id, out)` and `PhysicsBackend_GetArticulationSolverResidual(link, out)`: solver residual of the last step (position and velocity iteration, rms and max) for the whole scene of the object, or for the joints inside one articulation (contacts left out). `Unsupported` on PhysX 4.1 or with `PHYSX_BACKEND_SOLVER_RESIDUAL=0` | `GetSceneSolverResidual(obj, out r)`, `GetArticulationSolverResidual(body, out r)` |
| 4 | `PhysicsBackend_SetSceneMaxStepSize(id, seconds)` sets the object's scene to `ceil(dt / seconds)` equal steps (1–64, warning if capped). Zero disables subdivision. PhysX 5 only. Forces persist over the inner steps, kinematic targets interpolate, events accumulate until Unity fetches them, and residuals describe the last inner step. | `SetSceneMaxStepSize(obj, seconds)` |
| 5 | `PhysicsBackend_SetCompliantContact(id, stiffness, damping)` assigns a private force-spring material to a single-material PhysX 5 shape, preserving friction. Use positive N/m and nonnegative N·s/m. Reapply after replacing the shape or material. | `SetCompliantContact(collider, stiffness, damping)` |

## License

MIT. Third-party notices: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
