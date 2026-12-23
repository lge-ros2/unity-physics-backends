#pragma once

// Side channel: C entry points (PhysicsBackend_*) that reach PhysX features the Unity physics API does not forward.
// The caller names a backend object by the Unity EntityId of its engine object (Collider, Rigidbody, ArticulationBody);
// the backend reads that id from the object's userData at the offset Unity passed to InitializeSdk.
//
// Call from the main thread between simulation steps. Every entry point returns a SideChannelResult (0 = ok).

#include "physx/common/PxObjects.h"

#include <cstdint>

namespace backend::pxw
{
	enum SideChannelResult : int32_t
	{
		kSideChannelOk = 0,
		kSideChannelNotFound = -1,
		kSideChannelUnsupported = -2,
		kSideChannelInvalidArgument = -3,
	};

	// What PhysicsBackend_FindObject reports for an EntityId.
	enum SideChannelObjectKind : int32_t
	{
		kSideChannelKindNone = 0,
		kSideChannelKindShape = 1,
		kSideChannelKindLink = 2,
		kSideChannelKindBody = 3,
	};

	// Version of the PhysicsBackend_* ABI. Bumped whenever an entry point is added or changes.
	// 1: GetSideChannelVersion, FindObject. 2: ShareCollisionGroup. 3: GetSceneSolverResidual, GetArticulationSolverResidual.
	// 4: SetSceneMaxStepSize. 5: SetCompliantContact.
	constexpr uint32_t kSideChannelVersion = 5;

	// Handle of the registered object of the given kind (Shape, Link or Body) whose engine object carries entityId.
	// Dead links are never returned. Does not keep a lock: lock the handle again before using it.
	bool FindByEntityId(uint64_t entityId, Kind kind, Handle& out);
}
