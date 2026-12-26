#pragma once
#include <algorithm>
#include <cmath>
#include "flex.hpp"

#define HP_EQ_MAX_AXES HANGPRINTER_MAX_ANCHORS
#include "../../include/equilibrium.h"

// Columns hold the force and the moment about the centre of mass that a unit
// tension applies to the mover. Moments are divided by the RMS attachment
// distance so that all six rows are forces of comparable size.
static inline void build_wrench_matrix(const float mover[3], const float anchors[HANGPRINTER_MAX_ANCHORS][3],
                                       const float attachments[HANGPRINTER_MAX_ANCHORS][3], float invAttachmentRadius, int N, float *A) {
	build_direction_matrix(mover, anchors, N, A);
	for (int j = 0; j < N; ++j) {
		hp_wrench_moment(A, N, j, attachments[j][0] * invAttachmentRadius,
		                 attachments[j][1] * invAttachmentRadius, attachments[j][2] * invAttachmentRadius);
	}
}
