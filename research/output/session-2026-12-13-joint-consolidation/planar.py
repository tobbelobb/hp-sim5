"""Compare the fixed-budget Slideprinter fit under the two revisions on PYTHONPATH."""
from pathlib import Path

from autocal import autocal as cli
from autocal.fit_stage import fit_ellipse_dataset

cli._apply_optimizer_mode_env("legacy")
result = fit_ellipse_dataset(
    Path("autocal/data/five_points_bigger_deltas.json"),
    solve_restarts=1, solve_iterations=70, solve_optimizer="lbfgsb",
    pointwise_residual_mode="sampson", pointwise_filtering=True, pointwise_global_mad=True,
    sweep_wise_filtering=True, sweep_metric="outlier_ratio", use_noise_mean=True,
    sigma_source="auto", robust_debug=False, residuals_csv=None, generate_report=False,
    find_radii="global", find_buildup_factor="off", base_radii=[30.] * 3, buildup_factor=.636619,
    r0_bounds=None, b_bounds=None, r0_prior_sigma_mm=None, b_prior_sigma=None,
    spool_outer_iters=1, theta0_mode="infer", line_width=1., sigma_floor_mm=None,
    fd_eps_mm=1., regularization=1e-6, collector_args=[], fit_home_offsets=False,
    filter_schedule=["warmup"],
)
print(result["info_rank"], result["cost"], cli._m669_from_plan(result), cli._m666_from_plan(result))
