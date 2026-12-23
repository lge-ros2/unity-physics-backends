/*
 * Copyright (c) 2026 LG Electronics Inc.
 *
 * SPDX-License-Identifier: MIT
 */

using System;
using System.Runtime.InteropServices;
using UnityEngine;

namespace Lge.PhysicsBackend.PhysX5
{
	// Side channel into the PhysX 5 backend: PhysX features that the Unity physics API does not forward.
	// Objects are named by their Unity EntityId (Collider, Rigidbody, ArticulationBody); the backend maps it to its
	// own object. Call from the main thread, outside of a simulation step (e.g. from FixedUpdate or after import).
	// Every call is a no-op returning Result.Unavailable while PhysX 5 is not the active backend.
	public static class PhysX5Native
	{
		public enum Result
		{
			Ok = 0,
			NotFound = -1,
			Unsupported = -2,
			InvalidArgument = -3,
			// Not a backend code: PhysX 5 is not active, or its library predates the side channel.
			Unavailable = -100,
		}

		// Solver residual of the last simulation step: the impulses (N·s, N·m·s for angular constraints) the solver still
		// applied in its last position and velocity iteration. 0 when the solver converged.
		[StructLayout(LayoutKind.Sequential)]
		public struct SolverResidual
		{
			public float positionRms;
			public float positionMax;
			public float velocityRms;
			public float velocityMax;

			public override string ToString() =>
				$"position rms {positionRms:G4} max {positionMax:G4}, velocity rms {velocityRms:G4} max {velocityMax:G4}";
		}

		public enum ObjectKind
		{
			None = 0,
			Shape = 1,
			Link = 2,
			Body = 3,
		}

		// Lowest PhysicsBackend_GetSideChannelVersion() this wrapper works with.
		public const uint RequiredSideChannelVersion = 1;

		private const string Library = "PhysX5Backend";
		private const string LogPrefix = "[PhysX5Native] ";

		[DllImport(Library)]
		private static extern uint PhysicsBackend_GetSideChannelVersion();

		[DllImport(Library)]
		private static extern int PhysicsBackend_SetCompliantContact(ulong entityId, float stiffness, float damping);

		// Apply after collider creation and material assignment. Replacing the shape or material clears the override.
		public static Result SetCompliantContact(Collider collider, float stiffness, float damping)
		{
			if (Version < 5)
				return Result.Unavailable;
			return (Result)PhysicsBackend_SetCompliantContact(EntityIdOf(collider), stiffness, damping);
		}

		[DllImport(Library)]
		private static extern int PhysicsBackend_SetSceneMaxStepSize(ulong entityId, float seconds);

		// The object identifies the scene. Zero restores one simulation per Unity tick.
		public static Result SetSceneMaxStepSize(UnityEngine.Object obj, float seconds)
		{
			if (Version < 4)
				return Result.Unavailable;
			return (Result)PhysicsBackend_SetSceneMaxStepSize(EntityIdOf(obj), seconds);
		}

		[DllImport(Library)]
		private static extern int PhysicsBackend_FindObject(ulong entityId);

		[DllImport(Library)]
		private static extern int PhysicsBackend_ShareCollisionGroup(ulong linkEntityId, ulong withLinkEntityId);

		[DllImport(Library)]
		private static extern int PhysicsBackend_GetSceneSolverResidual(ulong entityId, out SolverResidual residual);

		[DllImport(Library)]
		private static extern int PhysicsBackend_GetArticulationSolverResidual(ulong linkEntityId, out SolverResidual residual);

		private static readonly object _lock = new object();
		private static bool _resolved;
		private static bool _available;
		private static uint _version;

		// True when PhysX 5 is the active backend and its library provides the side channel.
		// The backend is chosen at startup, so the answer is cached.
		public static bool IsAvailable
		{
			get
			{
				lock (_lock)
				{
					if (!_resolved)
					{
						_resolved = true;
						_available = Resolve(out _version);
					}
					return _available;
				}
			}
		}

		// Side channel version of the loaded library (0 when unavailable).
		public static uint Version => IsAvailable ? _version : 0;

		public static ulong EntityIdOf(UnityEngine.Object obj)
		{
			return obj == null ? 0UL : EntityId.ToULong(obj.GetEntityId());
		}

		// Kind of the backend object behind a Collider, Rigidbody or ArticulationBody (None if the backend has none).
		public static ObjectKind FindObject(UnityEngine.Object obj)
		{
			if (!IsAvailable || obj == null)
			{
				return ObjectKind.None;
			}
			return (ObjectKind)PhysicsBackend_FindObject(EntityIdOf(obj));
		}

		// Makes the articulation of `body` use the collision group of the articulation of `with`: none of their links
		// collide with each other, the same as links within one articulation. For ArticulationBody islands split off
		// one model; Physics.IgnoreCollision does not reach this backend per pair. Kept until the articulation is
		// destroyed. Needs side channel version 2.
		public static Result ShareCollisionGroup(ArticulationBody body, ArticulationBody with)
		{
			if (!IsAvailable || _version < 2)
			{
				return Result.Unavailable;
			}
			if (body == null || with == null)
			{
				return Result.InvalidArgument;
			}
			return (Result)PhysicsBackend_ShareCollisionGroup(EntityIdOf(body), EntityIdOf(with));
		}

		// Residual of the whole physics scene `obj` (a Collider, Rigidbody or ArticulationBody) is in: contacts, joints and
		// articulations. Unsupported when the scene was created with PHYSX_BACKEND_SOLVER_RESIDUAL=0. Needs version 3.
		public static Result GetSceneSolverResidual(UnityEngine.Object obj, out SolverResidual residual)
		{
			residual = default;
			if (!IsAvailable || _version < 3)
			{
				return Result.Unavailable;
			}
			if (obj == null)
			{
				return Result.InvalidArgument;
			}
			return (Result)PhysicsBackend_GetSceneSolverResidual(EntityIdOf(obj), out residual);
		}

		// Residual of the joints inside the articulation of `body` (PhysX leaves its contacts and external joints out).
		// Needs version 3.
		public static Result GetArticulationSolverResidual(ArticulationBody body, out SolverResidual residual)
		{
			residual = default;
			if (!IsAvailable || _version < 3)
			{
				return Result.Unavailable;
			}
			if (body == null)
			{
				return Result.InvalidArgument;
			}
			return (Result)PhysicsBackend_GetArticulationSolverResidual(EntityIdOf(body), out residual);
		}

		private static bool Resolve(out uint version)
		{
			version = 0;
			if (!PhysicsBackendInfo.IsActive)
			{
				return false;
			}
			try
			{
				version = PhysicsBackend_GetSideChannelVersion();
			}
			catch (Exception e) when (e is DllNotFoundException || e is EntryPointNotFoundException)
			{
				Debug.LogWarning(LogPrefix + "The loaded PhysX 5 library has no side channel (" + e.GetType().Name +
					"); PhysX 5 only features are disabled. Reinstall the native plugin.");
				return false;
			}
			if (version < RequiredSideChannelVersion)
			{
				Debug.LogWarning(LogPrefix + "Side channel version " + version + " is older than the required " +
					RequiredSideChannelVersion + "; PhysX 5 only features are disabled.");
				return false;
			}
			return true;
		}
	}
}
