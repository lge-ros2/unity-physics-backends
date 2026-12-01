// Drives the PhysicsBackend_* side channel entry points next to the Unity command entry point.
// Usage: side_channel_test [path/to/libBackend.so]

#include <dlfcn.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>

#include "IUnityInterface.h"
#include "IUnityLog.h"
#include "IUnityPhysicsBackendSystem.h"
#include "PhysicsCommands.h"
#include "PhysicsGeneralCommandData.h"
#include "PhysicsMaterialCommandData.h"
#include "PhysicsWorldCommandData.h"
#include "PhysicsBodyCommandData.h"
#include "PhysicsShapeCommandData.h"
#include "PhysicsArticulationCommandData.h"

#ifndef FALL_TEST_BACKEND_PATH
#define FALL_TEST_BACKEND_PATH "libPhysX5Backend.so"
#endif
#ifndef FALL_TEST_SDK
#define FALL_TEST_SDK 0
#endif

using namespace PhysicsCommands;
using Handle = Physics::SDKObjectHandle;

namespace
{
	// Engine objects carry their 64 bit id at this offset; not 0, so the offset handling is exercised.
	constexpr uint16_t kIdOffset = 8;

	// Kinds reported by PhysicsBackend_FindObject (PxSideChannel.h).
	constexpr int32_t kKindNone = 0;
	constexpr int32_t kKindShape = 1;
	constexpr int32_t kKindLink = 2;
	constexpr int32_t kKindBody = 3;

	using GetVersionFn = uint32_t (*)();
	using FindObjectFn = int32_t (*)(uint64_t);
	using ShareCollisionGroupFn = int32_t (*)(uint64_t, uint64_t);

	BackendEntryPoint g_entry = nullptr;
	int g_errorLogs = 0;
	int g_failures = 0;
	int g_checks = 0;
	Handle g_defaultMaterial = nullptr;

	void LogFn(UnityLogType type, const char* message, const char*, int)
	{
		if (type == kUnityLogTypeError)
		{
			++g_errorLogs;
			std::printf("  [backend error] %s\n", message);
		}
		else if (std::getenv("FALL_TEST_VERBOSE") != nullptr)
		{
			std::printf("  [backend log %d] %s\n", static_cast<int>(type), message);
		}
	}

	IUnityLog g_log{ {}, LogFn };

	bool RegisterFn(BackendEntryPoint ep)
	{
		g_entry = ep;
		return true;
	}

	IUnityPhysicsBackendSystem g_system{ {}, RegisterFn };

	IUnityInterface* GetInterface(UnityInterfaceGUID guid)
	{
		if (guid == GetUnityInterfaceGUID<IUnityLog>())
		{
			return reinterpret_cast<IUnityInterface*>(&g_log);
		}
		if (guid == GetUnityInterfaceGUID<IUnityPhysicsBackendSystem>())
		{
			return reinterpret_cast<IUnityInterface*>(&g_system);
		}
		return nullptr;
	}

	template <typename E, typename C>
	void Run(Handle obj, const Context& ctx, E id, C& cmd)
	{
		g_entry(obj, ctx, ETP(id), cmd);
	}

	bool Check(bool ok, const char* what)
	{
		++g_checks;
		if (!ok)
		{
			++g_failures;
			std::printf("  FAIL: %s\n", what);
		}
		return ok;
	}

	// An engine object: a zeroed buffer with the id at kIdOffset.
	void* FakeEngineObject(uint64_t id)
	{
		static std::map<uint64_t, std::unique_ptr<unsigned char[]>> buffers;
		auto& buffer = buffers[id];
		if (!buffer)
		{
			buffer.reset(new unsigned char[64]());
			std::memcpy(buffer.get() + kIdOffset, &id, sizeof(id));
		}
		return buffer.get();
	}

	Handle CreateWorld()
	{
		WorldData::CreateWorld cw;
		cw.jobWorkerCount = 1;
		cw.gravity = Physics::Vec3(0.0f, -9.81f, 0.0f);
		Run(nullptr, Context(), World::CreateWorld, cw);
		return cw.outWorld;
	}

	void DestroyWorld(Handle world)
	{
		ShapeData::DestroyShape dummy;
		Run(world, Context(world, nullptr), World::DestroyWorld, dummy);
	}

	Handle CreateBox(Handle world, uint64_t id)
	{
		ShapeData::CreateShape cs{};
		cs.geom.type = Physics::GeometryType::Box;
		cs.geom.boxGeometry.halfExtents = Physics::Vec3(0.1f, 0.1f, 0.1f);
		cs.materialPtr = g_defaultMaterial;
		cs.userData = FakeEngineObject(id);
		cs.flags = Physics::ShapeFlags::SceneQuery;
		Run(nullptr, Context(world, nullptr), Shape::CreateShape, cs);
		return cs.value;
	}

	void DestroyShape(Handle world, Handle shape)
	{
		ShapeData::DestroyShape ds;
		Run(shape, Context(world, nullptr), Shape::DestroyShape, ds);
	}

	Handle CreateStaticBody(Handle world, uint64_t id)
	{
		WorldData::CreateBody cb{};
		cb.pose = Physics::Pose(0, 0, 0, 0, 0, 0, 1);
		cb.isStatic = true;
		cb.flags = Physics::BodyFlags::Simulated;
		cb.userData = FakeEngineObject(id);
		Run(world, Context(world, nullptr), World::CreateBody, cb);
		return cb.outBody;
	}

	void AttachToBody(Handle world, Handle body, Handle shape)
	{
		BodyData::AttachShape as{};
		as.shape = shape;
		as.pose = Physics::Pose();
		as.forceLocalPose = true;
		Run(body, Context(world, body), Body::AttachShape, as);
	}

	Handle CreateArticulation(Handle world)
	{
		WorldData::CreateArticulation ca{};
		ca.flags = Physics::ArticulationFlags::ImmovableRoot | Physics::ArticulationFlags::DriveLimitsAsForces
			| Physics::ArticulationFlags::Simulated;
		Run(world, Context(world, nullptr), World::CreateArticulation, ca);
		return ca.outArticulation;
	}

	Handle CreateLink(Handle world, Handle art, Handle parent, float x, uint64_t id)
	{
		ArticulationData::CreateLink cl{};
		cl.parentLink = parent;
		cl.userData = FakeEngineObject(id);
		cl.pose = Physics::Pose(x, 5, 0, 0, 0, 0, 1);
		Run(art, Context(world, art), Articulation::CreateLink, cl);
		return cl.outNewLink;
	}

	void AttachToLink(Handle world, Handle link, Handle shape)
	{
		ArticulationLinkData::AttachShape as{};
		as.shape = shape;
		as.pose = Physics::Pose();
		Run(link, Context(world, link), Articulation::AttachShapeToLink, as);
	}

	// A free articulation of one 0.2 m box link at (x, 5, 0) that collides with everything.
	Handle CreateFreeBoxArticulation(Handle world, float x, uint64_t linkId, Handle& link)
	{
		WorldData::CreateArticulation ca{};
		ca.flags = Physics::ArticulationFlags::DriveLimitsAsForces | Physics::ArticulationFlags::Simulated;
		Run(world, Context(world, nullptr), World::CreateArticulation, ca);
		link = CreateLink(world, ca.outArticulation, nullptr, x, linkId);
		ShapeData::CreateShape cs{};
		cs.geom.type = Physics::GeometryType::Box;
		cs.geom.boxGeometry.halfExtents = Physics::Vec3(0.1f, 0.1f, 0.1f);
		cs.materialPtr = g_defaultMaterial;
		cs.flags = Physics::ShapeFlags::SceneQuery;
		Run(nullptr, Context(world, nullptr), Shape::CreateShape, cs);
		ShapeData::SetFilterData sf{};
		sf.data.belongsTo = 1;
		sf.data.collidesWith = 1;
		Run(cs.value, Context(world, nullptr), Shape::SetFilterData, sf);
		AttachToLink(world, link, cs.value);
		ArticulationLinkData::SetMass sm{};
		sm.value = 1.0f;
		Run(link, Context(world, link), Articulation::SetLinkMass, sm);
		ArticulationLinkData::RecomputeMassProperties rp;
		Run(link, Context(world, link), Articulation::RecomputeLinkMassProperties, rp);
		Handle list[1] = { ca.outArticulation };
		WorldData::AddActorsToScene aa{};
		aa.actors = list;
		aa.bufferSize = 1;
		Run(world, Context(world, nullptr), World::AddActorsToScene, aa);
		return ca.outArticulation;
	}

	float LinkX(Handle world, Handle link)
	{
		ArticulationLinkData::GetPose gp{};
		Run(link, Context(world, link), Articulation::GetLinkPose, gp);
		return gp.value.pos.x;
	}

	void SetImmovable(Handle world, Handle art, bool on)
	{
		ArticulationData::SetFlags sf{};
		sf.value = Physics::ArticulationFlags::ImmovableRoot;
		sf.enabled = on;
		Run(art, Context(world, art), Articulation::SetFlags, sf);
	}

	void Simulate(Handle world, int steps)
	{
		for (int i = 0; i < steps; ++i)
		{
			WorldData::Simulate sim;
			sim.deltaTime = 0.01f;
			Run(world, Context(world, nullptr), World::Simulate, sim);
		}
	}

	enum class GroupCase
	{
		Separate,          // two overlapping articulations, nothing shared
		Shared,            // b shares the group of a
		SharedThenRebuilt, // ... then both are rebuilt (ImmovableRoot toggled) and keep it
		ParentDestroyed,   // ... then a is destroyed and c is created where a was: c collides with b
	};

	// Two overlapping box articulations a (x = 0) and b (x = 0.1); how far apart b and its partner are after 0.5 s.
	float SeparationAfterOverlap(ShareCollisionGroupFn share, GroupCase which)
	{
		Handle world = CreateWorld();
		WorldData::SetGravity sg{};
		sg.value = Physics::Vec3(0.0f, 0.0f, 0.0f);
		Run(world, Context(world, nullptr), World::SetGravity, sg);
		Handle la = nullptr;
		Handle lb = nullptr;
		Handle a = CreateFreeBoxArticulation(world, 0.0f, 4001, la);
		Handle b = CreateFreeBoxArticulation(world, 0.1f, 4002, lb);
		if (which != GroupCase::Separate)
		{
			Check(share(4002, 4001) == 0, "ShareCollisionGroup finds both links");
		}
		if (which == GroupCase::SharedThenRebuilt)
		{
			for (Handle art : { a, b })
			{
				SetImmovable(world, art, true);
				Simulate(world, 1);
				SetImmovable(world, art, false);
			}
		}
		Handle partner = la;
		if (which == GroupCase::ParentDestroyed)
		{
			WorldData::DestoryArticulation da{};
			da.value = a;
			Run(world, Context(world, nullptr), World::DestroyArticulation, da);
			CreateFreeBoxArticulation(world, 0.0f, 4003, partner);
		}
		Simulate(world, 50);
		const float separation = LinkX(world, lb) - LinkX(world, partner);
		DestroyWorld(world);
		return separation;
	}

	void DestroyLink(Handle world, Handle art, Handle link)
	{
		ArticulationData::DestroyLink dl{};
		dl.value = link;
		Run(art, Context(world, art), Articulation::DestroyLink, dl);
	}
}

int main(int argc, char** argv)
{
	const std::string path = argc > 1 ? argv[1] : FALL_TEST_BACKEND_PATH;
	void* lib = dlopen(path.c_str(), RTLD_NOW);
	if (lib == nullptr)
	{
		std::printf("dlopen(%s) failed: %s\n", path.c_str(), dlerror());
		return 2;
	}
	auto load = reinterpret_cast<void (*)(IUnityInterfaces*)>(dlsym(lib, "UnityPluginLoad"));
	auto unload = reinterpret_cast<void (*)()>(dlsym(lib, "UnityPluginUnload"));
	auto getVersion = reinterpret_cast<GetVersionFn>(dlsym(lib, "PhysicsBackend_GetSideChannelVersion"));
	auto findObject = reinterpret_cast<FindObjectFn>(dlsym(lib, "PhysicsBackend_FindObject"));
	auto shareCollisionGroup = reinterpret_cast<ShareCollisionGroupFn>(dlsym(lib, "PhysicsBackend_ShareCollisionGroup"));
	if (load == nullptr || unload == nullptr || getVersion == nullptr || findObject == nullptr || shareCollisionGroup == nullptr)
	{
		std::printf("missing plugin exports\n");
		return 2;
	}

	IUnityInterfaces interfaces{};
	interfaces.GetInterface = GetInterface;
	load(&interfaces);
	if (g_entry == nullptr)
	{
		std::printf("backend did not register an entry point\n");
		return 2;
	}
	std::printf("side_channel_test: backend=%s (requested SDK %d)\n", path.c_str(), FALL_TEST_SDK);

	SdkData::InitializeSdk init;
	init.engineObjectIdOffset = kIdOffset;
	Run(nullptr, Context(), SDK::InitializeSdk, init);
	Check(init.result, "InitializeSdk");

	MaterialData::GetDefaultMaterial dm{};
	Run(nullptr, Context(), SDK::GetDefaultMaterial, dm);
	g_defaultMaterial = dm.value;
	Check(g_defaultMaterial != nullptr, "GetDefaultMaterial");

	// ---- (a) EntityId lookup of shapes, bodies and articulation links ----
	std::printf("[a] lookup\n");
	{
		Check(getVersion() >= 1, "side channel version");

		Handle world = CreateWorld();
		Handle body = CreateStaticBody(world, 1001);
		Handle bodyShape = CreateBox(world, 2001);
		AttachToBody(world, body, bodyShape);

		Handle art = CreateArticulation(world);
		Handle root = CreateLink(world, art, nullptr, 0.0f, 3001);
		Handle rootShape = CreateBox(world, 2002);
		AttachToLink(world, root, rootShape);
		Handle child = CreateLink(world, art, root, 1.0f, 3002);
		AttachToLink(world, child, CreateBox(world, 2003));

		Check(findObject(2001) == kKindShape, "body shape is found by its id");
		Check(findObject(2002) == kKindShape && findObject(2003) == kKindShape, "link shapes are found by their ids");
		Check(findObject(1001) == kKindBody, "rigid body is found by its id");
		Check(findObject(3001) == kKindLink && findObject(3002) == kKindLink, "links are found by their ids");
		Check(findObject(9999) == kKindNone, "unknown id is not found");
		Check(findObject(0) == kKindNone, "id 0 is never found");

		// destroyed objects drop out, even though the lookup cache still holds their handles
		DestroyShape(world, bodyShape);
		Check(findObject(2001) == kKindNone, "destroyed shape is not found");
		DestroyLink(world, art, child);
		Check(findObject(3002) == kKindNone, "destroyed link is not found");
		Check(findObject(3001) == kKindLink, "surviving link is still found");

		// shapes outlive their world as loose shapes until the engine destroys them (like Unity's colliders)
		DestroyWorld(world);
		Check(findObject(3001) == kKindNone && findObject(1001) == kKindNone, "links and bodies of a destroyed world are not found");
		Check(findObject(2002) == kKindShape, "a shape of a destroyed world is found until it is destroyed");
		DestroyShape(nullptr, rootShape);
		Check(findObject(2002) == kKindNone, "destroyed loose shape is not found");
	}

	// ---- (b) articulations sharing a collision group do not collide ----
	std::printf("[b] shared collision group\n");
	{
		Check(getVersion() >= 2, "side channel version has ShareCollisionGroup");
		const float apart = SeparationAfterOverlap(shareCollisionGroup, GroupCase::Separate);
		const float together = SeparationAfterOverlap(shareCollisionGroup, GroupCase::Shared);
		const float rebuilt = SeparationAfterOverlap(shareCollisionGroup, GroupCase::SharedThenRebuilt);
		const float orphan = SeparationAfterOverlap(shareCollisionGroup, GroupCase::ParentDestroyed);
		std::printf("  separation after 0.5 s: %.4f m on their own, %.4f m sharing a group, %.4f m after rebuilds, "
			"%.4f m against a new articulation once the group's owner is gone\n", apart, together, rebuilt, orphan);
		Check(apart > 0.19f, "overlapping articulations push each other apart");
		Check(std::fabs(together - 0.1f) < 1e-4f, "articulations sharing a group pass through each other");
		Check(std::fabs(rebuilt - 0.1f) < 1e-3f, "a shared group survives rebuilding either articulation");
		Check(orphan > 0.19f, "a new articulation does not get the group still held by the sharing one");
		Check(shareCollisionGroup(9999, 4001) == -1 && shareCollisionGroup(4001, 0) == -1, "unknown links are reported");
		{
			Handle world = CreateWorld();
			Handle art = CreateArticulation(world);
			Handle root = CreateLink(world, art, nullptr, 0.0f, 4101);
			CreateLink(world, art, root, 1.0f, 4102);
			Check(shareCollisionGroup(4102, 4101) == 0, "sharing within one articulation is a no-op");
			DestroyWorld(world);
		}
	}

	SdkData::ShutdownSdk shutdown;
	Run(nullptr, Context(), SDK::ShutdownSdk, shutdown);
	unload();
#ifndef TESTS_KEEP_BACKEND_LOADED
	dlclose(lib);
#endif
	Check(g_errorLogs == 0, "no backend error logs");
	std::printf("side_channel_test: %d checks, %d failures, %d error logs -> %s\n", g_checks, g_failures, g_errorLogs,
		g_failures == 0 ? "PASS" : "FAIL");
	return g_failures == 0 ? 0 : 1;
}
