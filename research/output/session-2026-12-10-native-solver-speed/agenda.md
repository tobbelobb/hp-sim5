# Investigation agenda

- Profile current native PGO engine on stock HP3, HP4 and HP5 motion and higher-iteration calibration-like loads. Completed across six workloads. Stock HP3 and HP5 spend little time in their one sweep.
- Compare direct inertia solves, a coupled predictor, adaptive stopping, warm starts and overrelaxation against the original solver and a tighter solve at the same timestep. Completed. Paired timings retain the host variability.
- Check difficult ratios, friction thresholds, forces, torques, energy, dynamic motion and calibration observations. Completed on bounded simulations. The coupled predictor uses the original solver through friction transitions. Full Autocal fitting and hardware validation remain open.
- Compare classical and learned updates on the frozen HP3 tangent. Completed. The active-set solve recovered the manufactured forces over the full parameter contrast and the learned linear proposal gave larger tail errors.
