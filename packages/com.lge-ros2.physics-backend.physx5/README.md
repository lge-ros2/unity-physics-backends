# PhysX 5 Physics Backend

PhysX 5.6.1 backend for Unity's GameObject physics, built on the Physics Backend Plugin API.

## Requirements

- Unity 6000.7.1f1 or newer (`upm/v0.3.0` and earlier: Unity 6.6 only)
- Linux x86_64 or Windows x86_64 (Editor and Standalone)

## Installation

Add one line to `Packages/manifest.json`:

```json
"com.lge-ros2.physics-backend.physx5": "https://github.com/lge-ros2/unity-physics-backends.git?path=/packages/com.lge-ros2.physics-backend.physx5#upm/v0.4.0"
```

Use an `upm/v*` tag: only those commits carry the native libraries (`main` has sources only).

## First run

On the first editor start after installing, the package copies
`Plugins~/linux/libPhysX5Backend.so` and `Plugins~/windows/PhysX5Backend.dll` to
`Assets/Plugins/PhysX5Backend/{linux,windows}/` (both, so either editor can build a player for the other OS),
writes a `VERSION` file with the package version and the SHA-256 of each library,
and configures the plugin importers (Editor + Standalone, x86_64, preloaded).

Restart the editor once so the native library is loaded. The installer logs a warning when a restart is needed
(`Tools/Physics Backend/Restart Editor`). Until then the null backend is active and nothing is simulated.
A library is replaced via temp file + move (Windows: the loaded DLL is renamed aside and deleted on a later start),
never overwritten in place, because overwriting a loaded library crashes the editor.

Add `Assets/Plugins/PhysX5Backend/` to your project `.gitignore`; the folder is generated.

For a batch build on a fresh clone, run `-executeMethod Lge.PhysicsBackend.PhysX5.Editor.NativePluginInstaller.Reinstall` once first.

## Selecting the backend

The selection is `m_CurrentBackendId` in `ProjectSettings/DynamicsManager.asset`.
`Project Settings > Physics > GameObject SDK` and the menu below write the same value. Restart the editor after switching.

## Menu (Tools > Physics Backend)

- `PhysX 4 (Built-in)`: Unity's built-in PhysX 4.1 integration (`PhysX` in the GameObject SDK dropdown).
- `PhysX 5`: this backend. Disabled until the library is loaded.
- `PhysX 4 Ref (dev)`: development backend (the same glue against PhysX 4.1). Not shipped; disabled unless installed manually.
- `Log Backend Info`: logs every registered integration and the current selection.
- `Reinstall Native Plugin`: copies the libraries again, e.g. after `Assets/Plugins/PhysX5Backend/` was deleted.
- `Restart Editor`: reopens the project.

## Build selection

Pass `-physicsBackend physx4|physx5` to a batch build to select the backend for that build.
When the final selection is not PhysX 5, the native library is excluded from the Standalone Linux / Windows build and restored afterwards.

## Runtime API

`Lge.PhysicsBackend.PhysX5.PhysicsBackendInfo`: `IntegrationId`, `BackendName`, `IsActive`, `Current`, `IsRegistered(id)`, `TryGetRegisteredIntegrations(...)`, `LogSummary()`.

## Limitations

See the repository README: `Physics.IgnoreCollision` is not forwarded by Unity (links of one articulation never collide with each other instead), and the Windows library has not been run in a Windows editor yet.
