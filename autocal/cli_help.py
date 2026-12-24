"""Two help views over the same parser; tuning flags always remain available."""
from __future__ import annotations

import argparse
import sys

_EVERYDAY = {
    "Calibration": {
        "help", "help_research", "machine_type", "dataset", "no_collect",
        "max_steps", "patience", "precision", "joint_sweeps",
    },
    "Collection and simulation": {
        "firmware", "config", "sim", "headless_sim", "collector_args", "speedup", "sweep_points", "dense_sweeps",
        "keep_sim_alive", "hp_sim_reset", "physics_substeps", "open_loop_motors", "servo_speedup", "matched_pairs",
        "extended_recording", "recording_mode",
    },
    "Output": {"verbose", "report"},
}
_RESEARCH = {
    "Research: compliance and force planning": {
        "force_contrast", "use_noise_mean", "compliance_probe", "compliance_probe_schedule",
        "compliance_bootstrap_sweeps", "compliance_probe_placement", "compliance_estimator", "known_rope_ea",
    },
    "Research: candidate planning": {
        "candidate_count", "delta_min", "delta_max", "regularization", "min_fixed_delta_spacing_mm",
    },
    "Diagnostics and advanced configuration": {
        "stage_artifacts", "full_auto_log", "residuals_csv", "research_replay",
        "write_sweep_config", "rrf_config", "klipper_config", "debug_sweep_actions",
        "extended_reference", "extended_reference_ws",
    },
}


class _ResearchHelp(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        parser._print_message(parser.format_help(research=True), sys.stdout)
        parser.exit()


class CalibrationArgumentParser(argparse.ArgumentParser):
    """Keep routine help compact without maintaining a second set of defaults."""

    def __init__(self, **kwargs):
        super().__init__(
            usage="%(prog)s [--machine-type TYPE] [--dataset PATH] [options]",
            epilog="Use --help-research for all tuning, diagnostics and advanced options.",
            **kwargs,
        )
        self.add_argument(
            "--help-research", nargs=0, action=_ResearchHelp,
            help="Show all calibration, diagnostic and advanced options and exit.",
        )

    def format_help(self, *, research: bool = False) -> str:
        formatter = self._get_formatter()
        formatter.add_usage(self.usage, self._actions, self._mutually_exclusive_groups)
        formatter.add_text(self.description)
        groups = {**_EVERYDAY, **_RESEARCH} if research else _EVERYDAY
        placed = set()
        for title, dests in groups.items():
            actions = [a for a in self._actions if a.dest in dests and a.help is not argparse.SUPPRESS]
            placed.update(a.dest for a in actions)
            if actions:
                formatter.start_section(title)
                formatter.add_arguments(actions)
                formatter.end_section()
        if research:
            extra = [a for a in self._actions if a.dest not in placed and a.help is not argparse.SUPPRESS]
            if extra:
                formatter.start_section("Other options")
                formatter.add_arguments(extra)
                formatter.end_section()
        formatter.add_text(None if research else self.epilog)
        return formatter.format_help()
