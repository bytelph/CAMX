#pragma once
#include "Sim/Common/sim_types.h"

namespace camx::sim {

// Extract local patches from the current visible surface only. A triangle
// spanning the entire stock face is clipped before being drawn in red.
void appendCollisionOverlay(TriMesh& out, const TriMesh& mesh, std::vector<Vec3> points,
                            double radius);

} // namespace camx::sim
