#pragma once
#include <algorithm>
#include <cmath>
#include "flex.hpp"

// Klipper uses double precision here. Float dual solves lose precision when
// bound constraints leave a rank-deficient free set (especially lambda=1e-5).

// Columns hold the force and the moment about the centre of mass that a unit
// tension applies to the mover. Moments are divided by the RMS attachment
// distance so that all six rows are forces of comparable size.
static inline void build_wrench_matrix(const float mover[3], const float anchors[HANGPRINTER_MAX_ANCHORS][3],
                                       const float attachments[HANGPRINTER_MAX_ANCHORS][3], float invAttachmentRadius, int N, float *A) {
	build_direction_matrix(mover, anchors, N, A);
	for (int j = 0; j < N; ++j) {
		const float ux = A[0 * N + j], uy = A[1 * N + j], uz = A[2 * N + j];
		const float rx = attachments[j][0] * invAttachmentRadius;
		const float ry = attachments[j][1] * invAttachmentRadius;
		const float rz = attachments[j][2] * invAttachmentRadius;
		A[3 * N + j] = ry * uz - rz * uy;
		A[4 * N + j] = rz * ux - rx * uz;
		A[5 * N + j] = rx * uy - ry * ux;
	}
}

static inline bool chol_decompose(double *G, int k);
static inline void chol_solve(const double *L, int k, const double *b, double *x);

// Cholesky factor of A_f A_f^T + lambda I (M x M), where A_f holds the
// columns of A listed in cols
static inline void factor_gram(const float *A, int M, int N, const int *cols, int k, float lambda, double *S) {
	for (int r = 0; r < M; ++r) {
		for (int c = 0; c <= r; ++c) {
			double acc = r == c ? lambda : 0.0f;
			for (int p = 0; p < k; ++p) {
				acc += double(A[r * N + cols[p]]) * A[c * N + cols[p]];
			}
			S[r * M + c] = acc;
			S[c * M + r] = acc;
		}
	}
	chol_decompose(S, M);
}

static inline void solve_min_norm_T(const float *A, int M, int N, const float *Fext, float lambda, float *T) {
	int cols[HANGPRINTER_MAX_ANCHORS] = { 0 };
	for (int j = 0; j < N; ++j) {
		cols[j] = j;
	}
	double S[6 * 6];
	factor_gram(A, M, N, cols, N, lambda, S);
	double y[6];
	double rhs[6];
	for (int row = 0; row < M; ++row) rhs[row] = Fext[row];
	chol_solve(S, M, rhs, y);
	for (int j = 0; j < N; ++j) {
		double acc = 0.0f;
		for (int r = 0; r < M; ++r) {
			acc += A[r * N + j] * y[r];
		}
		T[j] = acc;
	}
}

static inline void build_null_projector(const float *A, int M, int N, float lambda, float *P) {
	int cols[HANGPRINTER_MAX_ANCHORS] = { 0 };
	for (int j = 0; j < N; ++j) {
		cols[j] = j;
	}
	double S[6 * 6];
	factor_gram(A, M, N, cols, N, lambda, S);
	for (int c = 0; c < N; ++c) {
		double col[6], B[6];
		for (int r = 0; r < M; ++r) {
			col[r] = A[r * N + c];
		}
		chol_solve(S, M, col, B);
		for (int r = 0; r < N; ++r) {
			double Mrc = 0.0f;
			for (int k = 0; k < M; ++k) {
				Mrc += A[k * N + r] * B[k];
			}
			P[r * N + c] = (r == c ? 1.0f : 0.0f) - Mrc;
		}
	}
}

static inline void proj_nullspace(const float *P, int N, const float *v, float *out) {
	for (int r = 0; r < N; ++r) {
		double acc = 0.0f;
		for (int c = 0; c < N; ++c) {
			acc += P[r * N + c] * v[c];
		}
		out[r] = acc;
	}
}

static inline bool chol_decompose(double *G, int k) {
	const float eps = 1e-7;
	for (int i = 0; i < k; ++i) {
		for (int j = 0; j <= i; ++j) {
			double s = G[i * k + j];
			for (int p = 0; p < j; ++p) {
				s -= G[i * k + p] * G[j * k + p];
			}
			if (i == j) {
				if (s <= eps) {
					s = eps;
				}
				G[i * k + j] = std::sqrt(s);
			} else {
				G[i * k + j] = s / G[j * k + j];
			}
		}
		for (int j = i + 1; j < k; ++j) {
			G[i * k + j] = 0.0;
		}
	}
	return true;
}

static inline void chol_solve(const double *L, int k, const double *b, double *x) {
	double y[HANGPRINTER_MAX_ANCHORS] = { 0.0 };
	for (int i = 0; i < k; ++i) {
		double s = b[i];
		for (int p = 0; p < i; ++p) {
			s -= L[i * k + p] * y[p];
		}
		y[i] = s / L[i * k + i];
	}
	std::fill_n(x, k, 0.0);
	for (int i = k - 1; i >= 0; --i) {
		double s = y[i];
		for (int p = i + 1; p < k; ++p) {
			s -= L[p * k + i] * x[p];
		}
		x[i] = s / L[i * k + i];
	}
}

// Smallest tensions within [L, U] that balance the force and optional moment
// equations A T = F. Minimizes |A T - F|^2 + lambda |T|^2 for a small lambda
// with an active-set method. Every solve is of the M x M system
// A_f A_f^T + lambda I over the free tensions. Regularization makes it
// invertible; double intermediates retain accuracy at rank loss. The bound
// multipliers T_i - a_i^T y are in
// Newton, so tol is too.
static inline void solve_box_min_norm(const float *A, int M, int N, const float *Fext, float lambda, const float *L, const float *U, int max_iters, float tol, float *t) {
	bool isFree[HANGPRINTER_MAX_ANCHORS];
	int cols[HANGPRINTER_MAX_ANCHORS] = { 0 };
	double S[6 * 6];
	double r[6], y[6];

	// Start from the unbounded solution, clamped into the bounds
	for (int i = 0; i < N; ++i) {
		cols[i] = i;
	}
	factor_gram(A, M, N, cols, N, lambda, S);
	double rhs[6];
	for (int row = 0; row < M; ++row) rhs[row] = Fext[row];
	chol_solve(S, M, rhs, y);
	for (int i = 0; i < N; ++i) {
		t[i] = 0.0f;
		for (int row = 0; row < M; ++row) {
			t[i] += A[row * N + i] * y[row];
		}
		isFree[i] = t[i] > L[i] && t[i] < U[i];
		if (t[i] <= L[i]) {
			t[i] = L[i];
		} else if (t[i] >= U[i]) {
			t[i] = U[i];
		}
	}

	int released = -1;
	for (int it = 0; it < max_iters; ++it) {
		int k = 0;
		for (int i = 0; i < N; ++i) {
			if (isFree[i]) {
				cols[k++] = i;
			}
		}
		for (int row = 0; row < M; ++row) {
			r[row] = Fext[row];
			for (int i = 0; i < N; ++i) {
				if (!isFree[i]) {
					r[row] -= double(A[row * N + i]) * t[i];
				}
			}
		}
		factor_gram(A, M, N, cols, k, lambda, S);
		chol_solve(S, M, r, y);

		// Move the free tensions towards their optimum, stopping at the
		// first bound that gets in the way
		double alpha = 1.0f;
		int blocking = -1;
		double blockingBound = 0.0f;
		double step[HANGPRINTER_MAX_ANCHORS];
		for (int p = 0; p < k; ++p) {
			const int i = cols[p];
			double target = 0.0f;
			for (int row = 0; row < M; ++row) {
				target += A[row * N + i] * y[row];
			}
			step[p] = target - t[i];
			const double bound = step[p] > 0.0f ? U[i] : L[i];
			if (step[p] != 0.0f && (bound - t[i]) / step[p] < alpha) {
				alpha = (bound - t[i]) / step[p];
				blocking = i;
				blockingBound = bound;
			}
		}
		if (alpha < 0.0f) {
			alpha = 0.0f;
		}
		for (int p = 0; p < k; ++p) {
			t[cols[p]] += alpha * step[p];
		}
		if (blocking >= 0) {
			t[blocking] = blockingBound;
			isFree[blocking] = false;
			// A released lower bound may legitimately reach the upper bound
			// (or vice versa); continue optimizing the remaining tensions.
			continue;
		}

		// The free tensions are optimal. Release the bound tension that
		// most wants to move into its range, if any.
		double worst = tol;
		released = -1;
		for (int i = 0; i < N; ++i) {
			if (isFree[i] || U[i] <= L[i]) {
				continue;
			}
			double mu = t[i];
			for (int row = 0; row < M; ++row) {
				mu -= A[row * N + i] * y[row];
			}
			const double want = t[i] <= L[i] ? -mu : mu;
			if (want > worst) {
				worst = want;
				released = i;
			}
		}
		if (released < 0) {
			break;
		}
		isFree[released] = true;
	}
}
