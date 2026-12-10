"""Commit a stiffness proposal only with the geometry fitted under it."""
from __future__ import annotations

from dataclasses import dataclass

from autocal.compliance import physical_model_params_from_resolved_stiffness

CORRECTIVE_REFIT_FAILED = "corrective_refit_failed"


@dataclass(frozen=True)
class StiffnessAcceptance:
    """The applied stiffness estimate and, when blocked, a diagnostic proposal.

    The fit uses the applied estimate. The report carries its firmware export
    permissions and records a failed corrective refit for the stopping policy.
    """

    applied: dict | None = None
    blocked: dict | None = None
    blocked_reason: str | None = None

    @property
    def fit_options(self) -> dict:
        k, c, ea, _ = physical_model_params_from_resolved_stiffness(self.applied)
        return {
            "spring_k_multiplier": k,
            "structural_compliance_mm_per_n": c,
            "rope_stiffness_n": ea,
        }

    @property
    def estimated(self) -> bool:
        return physical_model_params_from_resolved_stiffness(self.applied)[3]

    def needs_refit(self, proposal: StiffnessAcceptance) -> bool:
        k, c, ea, _ = physical_model_params_from_resolved_stiffness(self.applied)
        new_k, new_c, new_ea, _ = physical_model_params_from_resolved_stiffness(proposal.applied)
        if abs(k - new_k) > 1e-4 or (c is None) != (new_c is None) or (ea is None) != (new_ea is None):
            return True
        if c is not None and (len(c) != len(new_c) or any(abs(a - b) > 1e-5 for a, b in zip(c, new_c))):
            return True
        return ea is not None and abs(ea - new_ea) > max(1.0, 1e-3 * abs(new_ea))

    def reject(self, proposal: StiffnessAcceptance, reason: str) -> StiffnessAcceptance:
        return StiffnessAcceptance(self.applied, proposal.applied, reason)

    @property
    def refit_failed(self) -> bool:
        return self.blocked_reason == CORRECTIVE_REFIT_FAILED

    def report(self) -> dict | None:
        failed = self.refit_failed
        if failed and self.applied is not None:
            return {
                **self.applied,
                CORRECTIVE_REFIT_FAILED: True,
                "rejected_candidate_stiffness": self.blocked,
            }
        if failed or self.blocked is not None:
            return {
                **(self.blocked or {}),
                "export_m666_s": False,
                "export_m666_1_c": False,
                **({"export_blocked_reason": self.blocked_reason} if self.blocked_reason else {}),
                **({CORRECTIVE_REFIT_FAILED: True} if failed else {}),
            }
        return self.applied
