#pragma once

#include "physx/common/PxObjects.h"

namespace backend::pxw
{
	// Called once per outer step with the actual inner interval. Diagnostics are opt-in.
	void DiagStep(WorldObj& world, float stepSeconds);
}
