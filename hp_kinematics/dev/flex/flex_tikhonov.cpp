#include <limits>
#include "force_solver.hpp"

void Flex::StaticForcesTikhonov(
	const float mover[3],
	const StaticForcesConfig &cfg,
	StaticForcesResult &out) const noexcept
{
	float *T = out.tensions;
	const bool hasAttachments = invAttachmentRadius > 0.0F;
	const int M = hasAttachments ? 6 : 3;
	const float lambda = hasAttachments ? cfg.lambdaMoments : cfg.lambda;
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
	for (size_t i = 0; i < numAnchors; ++i) {
		T[i] = 0.0f;
	}

	if (!cfg.ignoreGravity) {
		wrench[2] = cfg.massKg * cfg.g;
		solve_min_norm_T(A, M, numAnchors, wrench, lambda, T);
	}
	out.requestedForce[0] = wrench[0];
	out.requestedForce[1] = wrench[1];
	out.requestedForce[2] = wrench[2];

    // Tmin is a soft target in Tikhonov; only zero and Tmax are hard limits.
	if (!cfg.ignorePretension) {
		float P[HANGPRINTER_MAX_ANCHORS * HANGPRINTER_MAX_ANCHORS] = {0.0f};
		build_null_projector(A, M, numAnchors, lambda, P);
		for (int it = 0; it < cfg.maxItersTarget; ++it) {
			float gradient[HANGPRINTER_MAX_ANCHORS] = {0.0f};
			for (size_t i = 0; i < numAnchors; ++i) {
				float target_grad = 0.1f * (T[i] - (cfg.Tmin ? cfg.Tmin[i] : 0.0f));
				if (cfg.Tmax && T[i] > cfg.Tmax[i]) {
					target_grad += T[i] - cfg.Tmax[i];
				}
				if (cfg.Tmin && T[i] < cfg.Tmin[i]) {
					target_grad += T[i] - cfg.Tmin[i];
				}
				gradient[i] = target_grad;
			}
			float d[HANGPRINTER_MAX_ANCHORS] = {0.0f};
			proj_nullspace(P, numAnchors, gradient, d);
			float dn = 0.0f;
			for (size_t i = 0; i < numAnchors; ++i) {
				dn += d[i] * d[i];
			}
			if (dn < cfg.tol * cfg.tol) {
				break;
			}
			for (size_t i = 0; i < numAnchors; ++i) {
				T[i] -= cfg.stepDamp * d[i];
			}
		}
	}
	// Ignoring pretension must still respect physical tension limits.
	for (size_t i = 0; i < numAnchors; ++i) {
		if (T[i] < 0.0f) {
			T[i] = 0.0f;
		}
		if (cfg.Tmax && T[i] > cfg.Tmax[i]) {
			T[i] = cfg.Tmax[i];
		}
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
