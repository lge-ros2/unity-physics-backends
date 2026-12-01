#include "physx/common/PxSideChannel.h"
#include "physx/common/PxArticulation.h"
#include "physx/common/PxFilter.h"

#include "IUnityInterface.h"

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
