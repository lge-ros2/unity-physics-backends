#include "physx/common/PxDiag.h"

#include "core/Dispatch.h"
#include "physx/common/PxArticulation.h"
#include "physx/common/PxFilter.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <unordered_map>
#include <vector>


// Opt-in diagnostics (env BACKEND_DIAG=1): dumps every articulation once its structure has settled, then reports
// links that move implausibly fast. Meant for chasing instability that only shows up in real scenes.

namespace backend::pxw
{
	namespace
	{
		void LogSummary(const ArticulationObj& a, int index, float dt)
		{
			struct Group
			{
				size_t parent;
				unsigned depth;
				unsigned children = 0;
				double mass = 0;
			};
			std::vector<Group> groups;
			std::unordered_map<const LinkObj*, size_t> membership;
			unsigned dofs = 0, limited = 0, multi = 0, depth = 0, forks = 0;
			float minInertia = INFINITY, maxInertia = 0;
			float stiffness[2] = {}, damping[2] = {};
			// Links are created parent first. Collapse rigid edges before comparing adjacent masses.
			for (const LinkObj* link : a.links)
			{
				if (!link->link || (link->parent && !membership.count(link->parent)))
				{
					BACKEND_WARNF("[art-summary] #%d incomplete link hierarchy; skipping summary", index);
					return;
				}
				unsigned axes = 0;
				for (int axis = 0; link->parent && axis < artic::kAxisCount; ++axis)
				{
					const auto motion = DiagnosticMotion(*link, axis);
					if (motion == artic::Motion::Locked)
						continue;
					++axes;
					limited += motion == artic::Motion::Limited;
					const auto& motor = link->axes[axis].motor;
					const int kind = axis < 3 ? 0 : 1;
					stiffness[kind] = std::max(stiffness[kind], motor.stiffness);
					damping[kind] = std::max(damping[kind], motor.damping);
				}
				dofs += axes;
				multi += axes > 1;
				size_t group = 0;
				if (!link->parent)
					groups.push_back({0, 0});
				else
				{
					group = membership.at(link->parent);
					if (axes)
					{
						if (++groups[group].children == 2)
							++forks;
						groups.push_back({group, groups[group].depth + 1});
						group = groups.size() - 1;
						depth = std::max(depth, groups[group].depth);
					}
				}
				membership.emplace(link, group);
				groups[group].mass += link->link->getMass();
				const auto inertia = link->link->getMassSpaceInertiaTensor();
				minInertia = std::min(minInertia, inertia.minElement());
				maxInertia = std::max(maxInertia, inertia.maxElement());
			}
			double ratio = 1;
			for (const Group& group : groups)
			{
				const double parent = groups[group.parent].mass;
				if (group.mass > 0 && parent > 0)
					ratio = std::max(ratio, std::max(parent / group.mass, group.mass / parent));
			}
			const bool fixed = (a.flags & Physics::ArticulationFlags::ImmovableRoot) != Physics::ArticulationFlags::None;
			BACKEND_LOGF("[art-summary] #%d links=%zu dof=%u depth=%u forks=%u multi=%u limited=%u fixedBase=%d "
				"maxMassRatio=%g principalInertia=[%g,%g] angularMaxK/D=%g/%g linearMaxK/D=%g/%g "
				"stepSeconds=%g iterations=%u/%u", index, a.links.size(), dofs, depth, forks, multi, limited,
				fixed, ratio, minInertia, maxInertia, stiffness[0], damping[0], stiffness[1], damping[1],
				dt, a.positionIterations, a.velocityIterations);
		}

		// Env BACKEND_DIAG, or a file named BACKEND_DIAG in the working directory (the project folder when launched
		// from Unity Hub); the file is re-checked while running, so it can be created without restarting.
		enum class Mode { Off, Summary, Full };

		Mode DiagnosticMode()
		{
			const char* env = std::getenv("BACKEND_DIAG");
			if (env)
				return std::strcmp(env, "summary") == 0 ? Mode::Summary : Mode::Full;
			std::error_code ec;
			if (std::filesystem::exists("BACKEND_DIAG", ec))
				return Mode::Full;
			return std::filesystem::exists("BACKEND_DIAG_SUMMARY", ec) ? Mode::Summary : Mode::Off;
		}

		const char* MotionName(artic::Motion m)
		{
			switch (m)
			{
			case artic::Motion::Locked: return "Locked";
			case artic::Motion::Limited: return "Limited";
			case artic::Motion::Free: return "Free";
			}
			return "?";
		}

		const char* GeometryName(Physics::GeometryType type)
		{
			switch (type)
			{
			case Physics::GeometryType::Sphere: return "sphere";
			case Physics::GeometryType::Capsule: return "capsule";
			case Physics::GeometryType::Box: return "box";
			case Physics::GeometryType::ConvexMesh: return "convex";
			case Physics::GeometryType::TriangleMesh: return "trimesh";
			case Physics::GeometryType::Terrain: return "terrain";
			default: return "other";
			}
		}

		int IndexOf(const ArticulationObj& a, const LinkObj* l)
		{
			for (size_t i = 0; i < a.links.size(); ++i)
			{
				if (a.links[i] == l)
				{
					return static_cast<int>(i);
				}
			}
			return -1;
		}

		void Dump(const ArticulationObj& a, int artIndex)
		{
			BACKEND_LOGF("[diag] articulation #%d links=%zu iterations=%u/%u flags=%u", artIndex, a.links.size(),
				a.positionIterations, a.velocityIterations, static_cast<unsigned>(a.flags));
			for (size_t i = 0; i < a.links.size(); ++i)
			{
				const LinkObj& l = *a.links[i];
				if (l.link == nullptr)
				{
					continue;
				}
				const physx::PxTransform gp = l.link->getGlobalPose();
				const physx::PxVec3 inertia = l.link->getMassSpaceInertiaTensor();
				const physx::PxTransform com = l.link->getCMassLocalPose();
				BACKEND_LOGF("[diag]  link %zu parent=%d jointType=%d mass=%g inertia=(%g,%g,%g) com=(%g,%g,%g) "
					"damping=%g/%g maxJointVel=%g friction=%g pos=(%.4f,%.4f,%.4f) shapes=%zu",
					i, IndexOf(a, l.parent), static_cast<int>(l.jointType), l.link->getMass(), inertia.x, inertia.y,
					inertia.z, com.p.x, com.p.y, com.p.z, l.linearDamping, l.angularDamping, l.maxJointVelocity,
					l.friction, gp.p.x, gp.p.y, gp.p.z, l.shapes.size());
				if (l.parent != nullptr)
				{
					const physx::PxTransform pf = ToPx(l.parentFrame);
					const physx::PxTransform cf = ToPx(l.childFrame);
					BACKEND_LOGF("[diag]    frames parent=(%.4f,%.4f,%.4f | %.3f,%.3f,%.3f,%.3f) child=(%.4f,%.4f,%.4f | %.3f,%.3f,%.3f,%.3f)",
						pf.p.x, pf.p.y, pf.p.z, pf.q.x, pf.q.y, pf.q.z, pf.q.w, cf.p.x, cf.p.y, cf.p.z, cf.q.x, cf.q.y, cf.q.z,
						cf.q.w);
					for (size_t axis = 0; axis < l.axes.size(); ++axis)
					{
						const AxisConfig& cfg = l.axes[axis];
						if (cfg.motion == artic::Motion::Locked)
						{
							continue;
						}
						BACKEND_LOGF("[diag]    axis %zu %s limits=[%g,%g] drive stiffness=%g damping=%g forceLimit=%g target=%g "
							"targetVel=%g type=%d",
							axis, MotionName(cfg.motion), cfg.lowerLimit, cfg.upperLimit, cfg.motor.stiffness, cfg.motor.damping,
							cfg.motor.forceLimit, cfg.motor.target, cfg.motor.targetVelocity, static_cast<int>(cfg.motor.type));
					}
				}
				for (const ShapeObj* shape : l.shapes)
				{
					const physx::PxBounds3 b = physx::PxShapeExt::getWorldBounds(*shape->shape, *l.link);
					const physx::PxVec3 e = b.getExtents();
					BACKEND_LOGF("[diag]    shape %s extents=(%.4f,%.4f,%.4f) center=(%.4f,%.4f,%.4f)",
						GeometryName(shape->geometry.type), e.x, e.y, e.z, b.getCenter().x, b.getCenter().y,
						b.getCenter().z);
				}
			}
		}

		// Geometrically overlapping shapes on non-adjacent links, and whether the simulation filter lets them collide.
		void DumpSelfOverlaps(const ArticulationObj& a, int artIndex)
		{
			struct Entry
			{
				size_t link = 0;
				size_t shapeIndex = 0;
				const ShapeObj* shape = nullptr;
				physx::PxGeometryHolder geometry;
				physx::PxTransform pose;
			};
			std::vector<Entry> entries;
			for (size_t i = 0; i < a.links.size(); ++i)
			{
				const LinkObj& l = *a.links[i];
				if (l.link == nullptr)
				{
					continue;
				}
				for (size_t s = 0; s < l.shapes.size(); ++s)
				{
					const ShapeObj* shape = l.shapes[s];
					if (shape->shape == nullptr)
					{
						continue;
					}
					Entry e;
					e.link = i;
					e.shapeIndex = s;
					e.shape = shape;
					e.geometry = compat::CopyShapeGeometry(*shape->shape);
					e.pose = l.link->getGlobalPose() * shape->shape->getLocalPose();
					entries.push_back(e);
				}
			}

			int colliding = 0;
			int suppressed = 0;
			int shown = 0;
			for (size_t i = 0; i < entries.size(); ++i)
			{
				for (size_t j = i + 1; j < entries.size(); ++j)
				{
					const Entry& e0 = entries[i];
					const Entry& e1 = entries[j];
					if (e0.link == e1.link)
					{
						continue;
					}
					const LinkObj& l0 = *a.links[e0.link];
					const LinkObj& l1 = *a.links[e1.link];
					if (l0.parent == &l1 || l1.parent == &l0)
					{
						continue; // PhysX never collides adjacent links
					}
					physx::PxVec3 direction;
					physx::PxF32 depth = 0.0f;
					if (!physx::PxGeometryQuery::computePenetration(direction, depth, e0.geometry.any(), e0.pose, e1.geometry.any(), e1.pose)
						|| depth < 1e-4f)
					{
						continue;
					}
					const Physics::FilterData& f0 = e0.shape->filter;
					const Physics::FilterData& f1 = e1.shape->filter;
					physx::PxPairFlags pairFlags;
					const physx::PxFilterFlags verdict = SimulationFilterShader(0, e0.shape->shape->getSimulationFilterData(), 0,
						e1.shape->shape->getSimulationFilterData(), pairFlags, nullptr, 0);
					const bool collides = !(verdict & physx::PxFilterFlag::eSUPPRESS);
					(collides ? colliding : suppressed)++;
					if (shown < 40 && collides)
					{
						++shown;
						BACKEND_WARNF("[diag] selfOverlap art #%d link %zu(shape %zu %s) <-> link %zu(shape %zu %s) depth=%.4f ignorePairID=(%u,%u)",
							artIndex, e0.link, e0.shapeIndex, GeometryName(e0.shape->geometry.type), e1.link, e1.shapeIndex,
							GeometryName(e1.shape->geometry.type), depth, static_cast<unsigned>(f0.ignorePairID),
							static_cast<unsigned>(f1.ignorePairID));
					}
				}
			}
			BACKEND_LOGF("[diag] selfOverlap art #%d summary: %d overlapping pairs still colliding, %d suppressed by the filter, shapes=%zu",
				artIndex, colliding, suppressed, entries.size());
		}

		// Relative rotation of each non-fixed link to its parent at joint level (degrees) and its spin (rad/s).
		void LogJointAngles(const ArticulationObj& a, int artIndex, int t)
		{
			char buf[640];
			int n = std::snprintf(buf, sizeof(buf), "[diag] t=%d art #%d", t, artIndex);
			for (size_t i = 0; i < a.links.size() && n < 600; ++i)
			{
				const LinkObj& l = *a.links[i];
				if (l.link == nullptr || l.parent == nullptr || l.parent->link == nullptr || l.jointType == Physics::JointType::Fixed)
				{
					continue;
				}
				const physx::PxTransform pf = ToPx(l.parentFrame);
				const physx::PxTransform cf = ToPx(l.childFrame);
				physx::PxQuat r = pf.q.getConjugate() * l.parent->link->getGlobalPose().q.getConjugate() * l.link->getGlobalPose().q * cf.q;
				if (r.w < 0.0f)
				{
					r = -r;
				}
				n += std::snprintf(buf + n, sizeof(buf) - n, " %zu:%.1fdeg/w%.0f", i, r.getAngle() * 57.29578f,
					l.link->getAngularVelocity().magnitude());
			}
			BACKEND_LOGF("%s", buf);
		}

		bool HasShapes(const ArticulationObj& a)
		{
			for (const LinkObj* l : a.links)
			{
				if (!l->shapes.empty())
				{
					return true;
				}
			}
			return false;
		}
	}

	void DiagStep(WorldObj& world, float stepSeconds)
	{
		static thread_local unsigned long long step = 0;
		static thread_local Mode mode = Mode::Off;
		if (step % 100 == 0)
		{
			mode = DiagnosticMode();
		}
		++step;
		if (mode == Mode::Off)
		{
			return;
		}

		static thread_local int anomalyLines = 0;
		static thread_local int seriesLines = 0;

		int artIndex = 0;
		for (ArticulationObj* a : world.articulations)
		{
			if (!a->inPxScene || a->links.empty())
			{
				++artIndex;
				continue;
			}
			if (a->diagLinkCount != a->links.size())
			{
				a->diagLinkCount = a->links.size();
				a->diagStableSteps = 0;
			}
			else if (a->diagStableSteps < 61)
				++a->diagStableSteps;
			if (a->diagStableSteps == 30)
			{
				LogSummary(*a, artIndex, stepSeconds);
				if (mode == Mode::Full)
				{
					Dump(*a, artIndex);
					DumpSelfOverlaps(*a, artIndex);
				}
			}
			if (mode == Mode::Summary)
			{
				++artIndex;
				continue;
			}
			if (a->diagStableSteps >= 1 && a->diagStableSteps <= 60 && seriesLines < 400 && HasShapes(*a))
			{
				++seriesLines;
				LogJointAngles(*a, artIndex, a->diagStableSteps);
			}

			float worstSpeed = 0.0f;
			size_t worstLink = 0;
			for (size_t i = 0; i < a->links.size(); ++i)
			{
				const LinkObj& l = *a->links[i];
				if (l.link == nullptr || !a->inPxScene)
				{
					continue;
				}
				const physx::PxVec3 v = l.link->getLinearVelocity();
				const physx::PxVec3 w = l.link->getAngularVelocity();
				const float speed = v.magnitude();
				const float spin = w.magnitude();
				const bool bad = !std::isfinite(speed) || !std::isfinite(spin);
				if (bad || speed > worstSpeed)
				{
					worstSpeed = bad ? INFINITY : speed;
					worstLink = i;
				}
				if ((bad || speed > 3.0f || spin > 30.0f) && anomalyLines < 200)
				{
					++anomalyLines;
					const physx::PxTransform gp = l.link->getGlobalPose();
					BACKEND_WARNF("[diag] step %llu art #%d link %zu speed=%g spin=%g pos=(%.3f,%.3f,%.3f)", step, artIndex, i,
						speed, spin, gp.p.x, gp.p.y, gp.p.z);
				}
			}
			if (step % 200 == 0 && !a->links.empty())
			{
				const physx::PxTransform root = a->links[0]->link != nullptr ? a->links[0]->link->getGlobalPose() : physx::PxTransform(physx::PxIdentity);
				BACKEND_LOGF("[diag] step %llu art #%d inScene=%d links=%zu root=(%.3f,%.3f,%.3f) worstSpeed=%g (link %zu)", step,
					artIndex, a->inPxScene, a->links.size(), root.p.x, root.p.y, root.p.z, worstSpeed, worstLink);
			}
			++artIndex;
		}
	}
}
