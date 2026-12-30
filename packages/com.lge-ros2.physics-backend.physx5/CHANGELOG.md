# Changelog

## [0.4.2]

- Fix a native PhysX 5 crash when boxes or convex meshes contact dense convex faces. The contact reducer now handles the full SDK contact buffer without reducing mesh resolution.
- Restart Unity after the updated native plugin installs. Rebuild standalone players to include the fix.

## [0.4.1]

- Log valid `PHYSX_BACKEND_THREADS` overrides at info level once per effective worker count per process, instead of warning for every physics world. Invalid values still trigger warnings. Worker selection is unchanged.

## [0.4.0]

- Requires Unity 6000.7.1f1 or newer. Unity 6.7 changed the physics command IDs. Stay on `upm/v0.3.0` for Unity 6.6.
- Support clearing pending forces and torques on rigid bodies and articulation links, and reading and setting body wake counters.
- Side channel v4: `PhysX5Native.SetSceneMaxStepSize` subdivides a Unity physics tick into up to 64 native steps without increasing the Unity callback rate. Continuous forces persist across substeps.
- Side channel v5: `PhysX5Native.SetCompliantContact` sets spring stiffness and damping on a single-material collider without changing other colliders sharing the original material.
- Remove the eight-worker cap on the PhysX dispatcher. Set `PHYSX_BACKEND_THREADS=0` for synchronous execution.
- Set `BACKEND_DIAG=summary` to log articulation structure, mass ratios and drive gains without full diagnostics.

## [0.3.0]

- Side channel version 3: `PhysicsBackend_GetSceneSolverResidual` / `GetArticulationSolverResidual` (`PhysX5Native.GetSceneSolverResidual` / `GetArticulationSolverResidual`) report the solver residual of the last step, for the whole scene or the joints inside one articulation. Scenes are created with residual reporting on; `PHYSX_BACKEND_SOLVER_RESIDUAL=0` turns it off.

## [0.2.0]

- Side channel (version 1): C entry points `PhysicsBackend_*` that name backend objects by the Unity EntityId of their Collider, Rigidbody or ArticulationBody, for PhysX features the Unity physics API does not forward. `PhysicsBackend_FindObject` reports which backend object an id maps to.
- `Lge.PhysicsBackend.PhysX5.PhysX5Native`: C# wrapper of the side channel, inactive (no native calls) unless PhysX 5 is the active backend.
- Side channel version 2: `PhysicsBackend_ShareCollisionGroup` / `PhysX5Native.ShareCollisionGroup` puts an articulation into the collision group of another, so none of their links collide (`Physics.IgnoreCollision` pairs do not reach a custom backend). For ArticulationBody islands split off one model.
- `PHYSX_BACKEND_THREADS` (diagnostics): number of PhysX dispatcher threads; `0` runs every task on the simulating thread.

## [0.1.2]

- Wheel (1-DOF spherical) joint positions are continuous instead of wrapping at +-pi; drive targets beyond +-pi converge; limited axes clamp drive targets.
- Link order of GetLinkIndex / sorted link lists matches the joint data buffers.
- driveForce of Velocity/Target drives is reported; rebuilds keep root velocity and joint forces; explicit centers of mass are used for inertia.
- Capsule colliders had their cylinder part removed (half height converted twice).
- Heightfield cell diagonals match Unity; Rigidbody max linear velocity is no longer capped at 100 m/s; mass properties match Unity.
- No spurious collision/trigger exit+enter on filter changes; bounded event queues; exit events keep their ids on removals.
- Joints can connect to articulation links (grippers).

## [0.1.1]

- Fix: a link could read the joint position/velocity of another link (wrong DOF order when sibling links have children), which broke wheel odometry and PID control.
- Fix: Velocity/Target articulation drives work with zero gains (wheels of the NR).
- Links of one articulation no longer collide with each other (`Physics.IgnoreCollision` ids are not forwarded to custom backends).
- Windows x86_64 library (built by CI, not yet run in a Windows editor).

## [0.1.0]

- Initial scaffold: native plugin installer, backend selection menu, build backend selector, runtime diagnostics.
