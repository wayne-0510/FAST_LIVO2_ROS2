# Vendored: Sophus 1.22.10

- **Upstream repository:** `https://github.com/strasdat/Sophus`
- **Tag:** `1.22.10`
- **Commit:** `de0f8d3d92bf776271e16de56d1803940ebccab9`
- **License:** MIT (see `LICENSE.txt`)
- **Vendored contents:** Header-only `sophus/` directory (trimmed) and `LICENSE.txt` (no build scripts, tests, examples, Ceres integrations, or splines).
- **Removed from `sophus/`:** `ceres_local_parameterization.hpp`, `ceres_manifold.hpp`, `ceres_typetraits.hpp`, `spline.hpp`, `example_ensure_handler.cpp`.

## Integration Rationale (C1 Compatibility)

Upstream FAST-LIVO2 (`a621ff`) links against the legacy non-templated Sophus (`Sophus::SE3`), whose constructor `SO3(const Matrix3d& R)` converts `R` via `unit_quaternion_(R)` without re-orthogonalizing or checking `isOrthogonal(R)`. On real configs whose YAML `Rcl` matrices are rounded to 6 significant figures (`avia`, `NTU_VIRAL`, `HILTI22`, `MARS_LVIG`), `Rcw = Rcl * Rwi^T` slightly violates orthogonality beyond Sophus `1.22.10`'s strict `SOPHUS_ENSURE` threshold.

Therefore, `fast_livo_core/src/se3.h` (a **PRIVATE** internal header, not installed under `include/`) defines both macros before including `<sophus/se3.hpp>`:

- `SOPHUS_USE_BASIC_LOGGING` (avoids pulling in `fmt`)
- `SOPHUS_DISABLE_ENSURES` (bypasses `isOrthogonal(R)` ensure so `SO3d(R)` matches upstream `a621ff` behavior)

Both macros and the include path must be configured strictly `PRIVATE` to `fast_livo_core`.
