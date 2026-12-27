#include <limits>
#include "force_solver.hpp"

void Flex::StaticForcesQp(
	const float mover[3],
	const StaticForcesConfig &cfg,
	StaticForcesResult &out) const noexcept
{
	float *T = out.tensions;
	const bool hasAttachments = invAttachmentRadius > 0.0F;
	float A[6 * HANGPRINTER_MAX_ANCHORS] = {0.0f};
	float exits[HANGPRINTER_MAX_ANCHORS][3];
	LineExits(mover, exits);
	if (hasAttachments) {
		build_wrench_matrix(mover, exits, attachments, invAttachmentRadius, numAnchors, A);
	} else {
		build_direction_matrix(mover, exits, numAnchors, A);
	}

	// Requested force, followed by the requested moment (always zero)
	float wrench[6] = { 0.0F };
	if (!cfg.ignoreGravity) {
		wrench[2] = cfg.massKg * cfg.g;
	}
	out.requestedForce[0] = wrench[0];
	out.requestedForce[1] = wrench[1];
	out.requestedForce[2] = wrench[2];

	float L[HANGPRINTER_MAX_ANCHORS];
	float U[HANGPRINTER_MAX_ANCHORS];
	std::fill_n(L, numAnchors, 0.0);
	std::fill_n(U, numAnchors, std::numeric_limits<float>::infinity());
	for (size_t i = 0; i < numAnchors; ++i) {
		const float li = cfg.ignorePretension ? 0.0 : (cfg.Tmin ? cfg.Tmin[i] : 0.0);
		float ui = (cfg.Tmax ? cfg.Tmax[i] : std::numeric_limits<float>::infinity());
		if (ui < li) {
			ui = li;
		}
		L[i] = li;
		U[i] = ui;
	}

	solve_box_min_norm(A, hasAttachments ? 6 : 3, numAnchors, wrench,
		hasAttachments ? cfg.lambdaMoments : cfg.lambda, L, U,
		cfg.maxItersTarget, cfg.tol, T);

	applyA(A, numAnchors, T, out.achievedForce);
	out.residual[0] = out.requestedForce[0] - out.achievedForce[0];
	out.residual[1] = out.requestedForce[1] - out.achievedForce[1];
	out.residual[2] = out.requestedForce[2] - out.achievedForce[2];
	out.supportedGravityFrac = 0.0f;
	if (!cfg.ignoreGravity && out.requestedForce[2] > 1e-9f) {
		out.supportedGravityFrac = out.achievedForce[2] / out.requestedForce[2];
	}
}
