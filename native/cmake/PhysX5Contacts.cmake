# Copyright (c) 2026 LG Electronics Inc.
# SPDX-License-Identifier: MIT

# PhysX 5.6.1 generates up to MAX_CONTACTS points but the PCM reducer still
# reserves 64 indices. Compile a corrected copy without modifying the submodule.
cmake_minimum_required(VERSION 3.19)
function(fix_pcm_capacity)
	set(original "${PHYSX_ROOT_DIR}/source/geomutils/src/pcm/GuPersistentContactManifold.cpp")
	set(patched "${CMAKE_BINARY_DIR}/GuPersistentContactManifold.cpp")
	get_target_property(sources PhysXCommon SOURCES)
	file(READ "${original}" code)
	string(REPLACE "PxU8 candidates[64];"
		"static_assert(PxContactBuffer::MAX_CONTACTS <= 256, \"Widen PCM indices\");
	PxU8 candidates[PxContactBuffer::MAX_CONTACTS];"
		fixed "${code}")
	if (NOT original IN_LIST sources OR fixed STREQUAL code)
		message(FATAL_ERROR "PhysX PCM source changed; review the contact capacity fix before upgrading")
	endif()
	file(CONFIGURE OUTPUT "${patched}" CONTENT "@fixed@" @ONLY)
	list(REMOVE_ITEM sources "${original}")
	set_property(TARGET PhysXCommon PROPERTY SOURCES "${sources};${patched}")
	if (PCM_SANITIZE)
		set_property(SOURCE "${patched}" TARGET_DIRECTORY PhysXCommon APPEND PROPERTY
			COMPILE_OPTIONS "-fsanitize=${PCM_SANITIZE}" -fno-omit-frame-pointer -fno-sanitize=vptr)
	endif()
endfunction()

cmake_language(DEFER CALL fix_pcm_capacity)
