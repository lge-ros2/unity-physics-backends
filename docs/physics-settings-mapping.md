# Unity Physics Settings -> backend commands

Commands observed with `PHYSX5_BACKEND_TRACE=1` on Unity 6000.6.7f1 (test project, default settings).
"PhysX 5 mapping" is what the backend does with them (0.1.2).

| Unity setting | Command | Observed value | PhysX 5 mapping |
|---|---|---|---|
| Log Verbosity | `SDK::SetErrorVerbosityLevel` | `Verbose` | `PxErrorCallback` filtering (Disabled .. Debug) |
| Gravity | `World::SetGravity` | (0,-9.81,0) | `PxSceneDesc::gravity`, `PxScene::setGravity` |
| Bounce Threshold | `World::SetBounceThreshold`, `CreateWorld.bounceThreshold` | 2 | `PxSceneDesc::bounceThresholdVelocity` |
| Scratch buffer | `World::SetScratchBufferChunkCount` | 4 | stored only; `simulate` runs without a caller-provided scratch block |
| Solver type | `CreateWorld.solverType` | 0 (PGS), 1 = TGS | `PxSceneDesc::solverType` (ePGS / eTGS) |
| Broadphase | `CreateWorld.broadphaseType` | 2 (ABP) | `PxSceneDesc::broadPhaseType` (eSAP / eMBP / eABP) |
| Friction type | `CreateWorld.frictionType` | 0 (patch) | patch only in 5.x; other values are ignored with a warning |
| Contact pairs mode | `CreateWorld.contactPairsMode` | 0 | `kineKineFilteringMode` / `staticKineFilteringMode` = eKEEP |
| World bounds / subdivisions | `CreateWorld.worldMin/Max/worldSubdivisions` | +-256, 8 | MBP regions from the bounds (`PxBroadPhaseExt::createRegionsFromWorldBounds`, subdivisions clamped to 1..64); unused for SAP/ABP |
| Incremental static broadphase | `CreateWorld.enableIncrementalStaticBroadphase` | 1 | not used |
| Adaptive force | `CreateWorld.enableAdaptiveForce` | 0 | ignored (removed in 5.x) |
| Enhanced determinism | `CreateWorld.enableEnhancedDeterminism` | 0 | `PxSceneFlag::eENABLE_ENHANCED_DETERMINISM` |
| Fast motion threshold | `CreateWorld.fastMotionThreshold` | float max | `PxSceneDesc::ccdThreshold` when > 0; `eENABLE_CCD` is always set |
| Job worker count | `CreateWorld.jobWorkerCount` | 31 (main), 15 (import worker) | `PxDefaultCpuDispatcherCreate`, clamped to 1..min(hardware threads, 8) |
| Default material | `SDK::GetDefaultMaterial`, `SetMaterialConfiguration` | friction 0.6/0.6, bounciness 0 | `PxMaterial` |
| Material combine modes | `SDK::SetMaterialCombineModes` | Average/Average | `PxMaterial::setFrictionCombineMode`, `setRestitutionCombineMode` |
| Improved patch friction | `SDK::SetImprovedPatchFrictionEnabledGlobal` | 0 in the test project | no flag in 5.x (`PxMaterialFlag::eIMPROVED_PATCH_FRICTION` on the 4.1 reference backend) |
| Default Contact Offset | `Shape::SetContactOffset` | 0.01 | `PxShape::setContactOffset` |
| Default Solver Iterations / Velocity Iterations | `Body::SetSolverIterationsOverride` | position=6, velocity=1 | `setSolverIterationCounts` (bodies and articulations) |
| Sleep Threshold | `Body::SetSleepThresholdOverride` | 0.005 | `setSleepThreshold` |
| Default Max Depenetration Velocity | `Body::SetMaxDepenetrationVelocity` | 10 | `setMaxDepenetrationVelocity` |
| Rigidbody Mass | `Body::SetMass` | 1 | `PxRigidBodyExt::setMassAndUpdateInertia` (explicit center of mass kept) |
| Rigidbody Drag / Angular Drag | `Body::SetDamping` | linear 0, angular 0.05 | `setLinearDamping`, `setAngularDamping` |

## Notes

- Per-body values (solver iterations, sleep threshold, max depenetration velocity, damping, mass) are sent for every `Rigidbody` creation, not only when they differ from a default.
- The target object of a command is passed as `sdkObject` (world for `World::`, body for `Body::`, shape for `Shape::`). `ctx.world` is the owning world; `ctx.body` is the owning body for `Shape::` commands.
- Adding a `Rigidbody` to a collider that already has a static shape triggers `Shape::DestroyShape` followed by `Shape::CreateShape`.
- `GetFilterData`, `SetFilterData` and `GetActorDescriptor` are called several times per shape and must be cheap.
- The test project uses Unity defaults. CLOiSim's own settings differ (TGS solver, enhanced determinism and improved patch friction enabled).
