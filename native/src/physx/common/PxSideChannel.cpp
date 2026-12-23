#include "physx/common/PxSideChannel.h"
#include "physx/common/PxArticulation.h"
#include "physx/common/PxFilter.h"
#include "physx/common/PhysXSdk.h"
#include "PxCompat.h"

#include "IUnityInterface.h"

#include <cmath>
#include <cstring>
#include <mutex>
#include <unordered_map>

namespace backend::pxw
{
	namespace
	{
		constexpr Kind kLookupKinds[] = { Kind::Shape, Kind::Link, Kind::Body };

		uint64_t ReadEntityId(const void* userData)
		{
			uint64_t id = 0;
			if (userData != nullptr)
			{
				std::memcpy(&id, static_cast<const uint8_t*>(userData) + EngineObjectIdOffset(), sizeof(id));
			}
			return id;
		}

		// Engine object id of a registered object; the caller holds its domain. 0 for dead links and unknown kinds.
		uint64_t EntityIdOf(Kind kind, void* obj)
		{
			switch (kind)
			{
			case Kind::Shape:
				return ReadEntityId(static_cast<const ShapeObj*>(obj)->userData);
			case Kind::Body:
				return ReadEntityId(static_cast<const BodyObj*>(obj)->userData);
			case Kind::Link:
			{
				const auto* link = static_cast<const LinkObj*>(obj);
				return link->dead ? 0 : ReadEntityId(link->userData);
			}
			default:
				return 0;
			}
		}

		// Locks h and reads its id. 0 when h is not (or no longer) a registered object of that kind.
		uint64_t LockedEntityId(Handle h, Kind kind)
		{
			Lock lock(Target{ kind, h });
			return lock ? EntityIdOf(kind, lock.get<void>()) : 0;
		}

		struct CacheKey
		{
			uint64_t id;
			Kind kind;
			bool operator==(const CacheKey& o) const { return id == o.id && kind == o.kind; }
		};

		struct CacheKeyHash
		{
			size_t operator()(const CacheKey& k) const
			{
				return std::hash<uint64_t>()(k.id) ^ (static_cast<size_t>(k.kind) << 1);
			}
		};

		// EntityId -> handle, filled by a full scan on a miss. Entries can go stale (destroyed objects, reused
		// addresses); every hit is checked against the registry and the id before it is returned.
		std::mutex g_cacheMutex;
		std::unordered_map<CacheKey, Handle, CacheKeyHash> g_cache;

		bool CachedHandle(const CacheKey& key, Handle& out)
		{
			std::lock_guard<std::mutex> guard(g_cacheMutex);
			const auto it = g_cache.find(key);
			if (it == g_cache.end())
			{
				return false;
			}
			out = it->second;
			return true;
		}

		void RebuildCache()
		{
			std::unordered_map<CacheKey, Handle, CacheKeyHash> fresh;
			for (const Kind kind : kLookupKinds)
			{
				for (const Handle h : AllHandles(kind))
				{
					const uint64_t id = LockedEntityId(h, kind);
					if (id != 0)
					{
						fresh[CacheKey{ id, kind }] = h;
					}
				}
			}
			std::lock_guard<std::mutex> guard(g_cacheMutex);
			g_cache.swap(fresh);
		}
	}

	bool FindByEntityId(uint64_t entityId, Kind kind, Handle& out)
	{
		if (entityId == 0)
		{
			return false;
		}
		const CacheKey key{ entityId, kind };
		Handle h = nullptr;
		if (CachedHandle(key, h) && LockedEntityId(h, kind) == entityId)
		{
			out = h;
			return true;
		}
		RebuildCache();
		if (CachedHandle(key, h) && LockedEntityId(h, kind) == entityId)
		{
			out = h;
			return true;
		}
		return false;
	}
}

using namespace backend::pxw;

extern "C" UNITY_INTERFACE_EXPORT uint32_t PhysicsBackend_GetSideChannelVersion()
{
	return kSideChannelVersion;
}

extern "C" UNITY_INTERFACE_EXPORT int32_t PhysicsBackend_SetCompliantContact(
	uint64_t entityId, float stiffness, float damping)
{
	if (!entityId || !std::isfinite(stiffness) || stiffness <= 0 || !std::isfinite(damping) || damping < 0)
		return kSideChannelInvalidArgument;
#if BACKEND_PHYSX_SDK == 5
	Handle h = nullptr;
	if (!FindByEntityId(entityId, Kind::Shape, h))
		return kSideChannelNotFound;
	Lock lock(Target{ Kind::Shape, h });
	auto* obj = lock ? lock.get<ShapeObj>() : nullptr;
	if (!obj || !obj->shape || EntityIdOf(Kind::Shape, obj) != entityId)
		return kSideChannelNotFound;

	// The Unity material may be shared with rigid shapes. Only this shape owns the override.
	physx::PxMaterial* source = nullptr;
	if (obj->shape->getNbMaterials() != 1 || !obj->shape->getMaterials(&source, 1))
		return kSideChannelUnsupported;
	auto* material = backend::physx_sdk::GetPhysics()->createMaterial(
		source->getStaticFriction(), source->getDynamicFriction(), 0.f);
	if (!material)
		return kSideChannelUnsupported;
	material->setFlags(source->getFlags());
	material->setFrictionCombineMode(source->getFrictionCombineMode());
	material->setRestitution(-stiffness);
	material->setDamping(damping);
	obj->shape->setMaterials(&material, 1);
	material->release();
	return kSideChannelOk;
#else
	return kSideChannelUnsupported;
#endif
}

// SideChannelObjectKind of the object carrying entityId (shape first, then link, then body); kSideChannelKindNone if none.
extern "C" UNITY_INTERFACE_EXPORT int32_t PhysicsBackend_FindObject(uint64_t entityId)
{
	Handle h = nullptr;
	if (FindByEntityId(entityId, Kind::Shape, h))
	{
		return kSideChannelKindShape;
	}
	if (FindByEntityId(entityId, Kind::Link, h))
	{
		return kSideChannelKindLink;
	}
	if (FindByEntityId(entityId, Kind::Body, h))
	{
		return kSideChannelKindBody;
	}
	return kSideChannelKindNone;
}

// Makes the articulation of linkEntityId use the collision group of the articulation of withLinkEntityId: no shape of
// either collides with a shape of the other (the links of one articulation never collide, see EncodeShapeFilter).
// For ArticulationBody islands split off one model, whose links Unity's Physics.IgnoreCollision cannot reach here.
// Lasts until the articulation is destroyed; a rebuild keeps it, and the group id stays reserved while either holds it.
extern "C" UNITY_INTERFACE_EXPORT int32_t PhysicsBackend_ShareCollisionGroup(uint64_t linkEntityId, uint64_t withLinkEntityId)
{
	Handle link = nullptr;
	Handle with = nullptr;
	if (!FindByEntityId(linkEntityId, Kind::Link, link) || !FindByEntityId(withLinkEntityId, Kind::Link, with))
	{
		return kSideChannelNotFound;
	}
	Lock lock(Target{ Kind::Link, link }, Target{ Kind::Link, with });
	if (!lock)
	{
		return kSideChannelNotFound;
	}
	ArticulationObj* a = lock.get<LinkObj>(0)->art;
	ArticulationObj* b = lock.get<LinkObj>(1)->art;
	if (a == nullptr || b == nullptr)
	{
		return kSideChannelNotFound;
	}
	if (a == b || a->collisionGroup == b->collisionGroup)
	{
		return kSideChannelOk;
	}
	RetainArticulationCollisionGroup(b->collisionGroup);
	ReleaseArticulationCollisionGroup(a->collisionGroup);
	a->collisionGroup = b->collisionGroup;
	for (LinkObj* l : a->links)
	{
		for (ShapeObj* shape : l->shapes)
		{
			UpdateShapeSimulationFilter(*shape);
		}
	}
	return kSideChannelOk;
}

namespace
{
	// The world of the link, body or shape that carries entityId; locks it while `use` runs.
	template <typename F>
	int32_t WithWorldOf(uint64_t entityId, F&& use)
	{
		Handle h = nullptr;
		if (FindByEntityId(entityId, Kind::Link, h))
		{
			Lock lock(Target{ Kind::Link, h });
			const LinkObj* l = lock ? lock.get<LinkObj>() : nullptr;
			return l != nullptr && l->art != nullptr ? use(l->art->world) : kSideChannelNotFound;
		}
		if (FindByEntityId(entityId, Kind::Body, h))
		{
			Lock lock(Target{ Kind::Body, h });
			const BodyObj* b = lock ? lock.get<BodyObj>() : nullptr;
			return b != nullptr ? use(b->world) : kSideChannelNotFound;
		}
		if (FindByEntityId(entityId, Kind::Shape, h))
		{
			Lock lock(Target{ Kind::Shape, h });
			const ShapeObj* s = lock ? lock.get<ShapeObj>() : nullptr;
			if (s == nullptr)
			{
				return kSideChannelNotFound;
			}
			WorldObj* world = s->owner != nullptr ? s->owner->world
				: s->ownerLink != nullptr && s->ownerLink->art != nullptr ? s->ownerLink->art->world : nullptr;
			return use(world);
		}
		return kSideChannelNotFound;
	}
}

extern "C" UNITY_INTERFACE_EXPORT int32_t PhysicsBackend_SetSceneMaxStepSize(uint64_t entityId, float seconds)
{
#if BACKEND_PHYSX_SDK == 5
	if (!std::isfinite(seconds) || seconds < 0.0f)
		return kSideChannelInvalidArgument;
	return WithWorldOf(entityId, [&](WorldObj* world) {
		if (!world)
			return kSideChannelNotFound;
		world->maxStepSize = seconds;
		world->substepLimitReported = false;
		return kSideChannelOk;
	});
#else
	return kSideChannelUnsupported;
#endif
}

// Residuals of the last simulation step: out[0..3] = position iteration rms, max, velocity iteration rms, max (the
// impulses the solver still applied in its last iteration; 0 when fully converged).
// Scene: every constraint of the world of the object (contacts, joints, articulations). Unsupported when the world
// was created with reporting off (PHYSX_BACKEND_SOLVER_RESIDUAL=0) or on PhysX 4.1.
extern "C" UNITY_INTERFACE_EXPORT int32_t PhysicsBackend_GetSceneSolverResidual(uint64_t entityId, float* out)
{
	if (out == nullptr)
	{
		return kSideChannelInvalidArgument;
	}
	return WithWorldOf(entityId, [&](WorldObj* world) {
		if (world == nullptr || world->scene == nullptr)
		{
			return static_cast<int32_t>(kSideChannelNotFound);
		}
		return static_cast<int32_t>(backend::compat::ReadSceneSolverResidual(*world->scene, out) ? kSideChannelOk : kSideChannelUnsupported);
	});
}

// Articulation of the link: its internal joints only (PhysX leaves contacts and external joints out).
extern "C" UNITY_INTERFACE_EXPORT int32_t PhysicsBackend_GetArticulationSolverResidual(uint64_t linkEntityId, float* out)
{
	if (out == nullptr)
	{
		return kSideChannelInvalidArgument;
	}
	Handle h = nullptr;
	if (!FindByEntityId(linkEntityId, Kind::Link, h))
	{
		return kSideChannelNotFound;
	}
	Lock lock(Target{ Kind::Link, h });
	const LinkObj* l = lock ? lock.get<LinkObj>() : nullptr;
	if (l == nullptr || l->art == nullptr || l->art->art == nullptr || !l->art->inPxScene)
	{
		return kSideChannelNotFound;
	}
	return backend::compat::ReadArticulationSolverResidual(*l->art->art, out) ? kSideChannelOk : kSideChannelUnsupported;
}
