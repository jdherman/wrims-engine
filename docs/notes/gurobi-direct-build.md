# Gurobi Direct Build Notes

Summary of changes:
- Added a direct-build Gurobi path that constructs the model in memory from `SolverData` instead of reading a `.lp` file.
- Made LP writing for Gurobi respect the global ILP logging flags (no forced LP writes).
- Guarded Gurobi ILP output writes when LP logging is disabled and ensured `dvar_effective` is available for value logs.
- Updated `ControllerBatch` to use the direct-build path and only write ILP files when logging is enabled.
