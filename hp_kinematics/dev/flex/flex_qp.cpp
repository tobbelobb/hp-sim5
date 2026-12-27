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
	std::copy_n(wrench, 3, out.requestedForce);
	const hp_force_problem problem = { hasAttachments ? 6 : 3, static_cast<int>(numAnchors), A, wrench,
	                                   hasAttachments ? cfg.lambdaMoments : cfg.lambda, cfg.tol, cfg.maxItersTarget };
	const hp_force_limits limits = { cfg.Tmin, cfg.Tmax, cfg.ignorePretension };
	hp_box_workspace work;
	if (hp_solve_bounded_tensions(&problem, &limits, &work, T) == HP_FORCE_INVALID) {
		std::fill_n(T, numAnchors, 0.0F);
	}

	applyA(A, numAnchors, T, out.achievedForce);
	out.residual[0] = out.requestedForce[0] - out.achievedForce[0];
	out.residual[1] = out.requestedForce[1] - out.achievedForce[1];
	out.residual[2] = out.requestedForce[2] - out.achievedForce[2];
	out.supportedGravityFrac = 0.0f;
	if (!cfg.ignoreGravity && out.requestedForce[2] > 1e-9f) {
		out.supportedGravityFrac = out.achievedForce[2] / out.requestedForce[2];
	}
}
