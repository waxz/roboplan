# Code for the motion planning cookbook

One C++ program per chapter. Each prints the chapter's numbers and checks its claims (`[ok]` / `[FAIL]`); a failed
claim makes it exit with status 1.

```
code/
  CMakeLists.txt          builds every src/*/ch*.cpp it can (skips groups whose libraries are missing)
  run_all.sh              configure + build + run all + draw figures; --sanitize, --tsan, name filters
  plot_figures.py         figures from the CSV files the demos write into out/
  include/mc/common.hpp   checks, CSV, RNG, planar arm, 2D clearance, exact edge check (header-only)
  include/mc/ur5.hpp      roboplan's UR5 scene (+ optional shelf and pillar)
  include/mc/anymal.hpp   ANYmal D (Pinocchio, free-flyer), standing pose
  src/plain/              Eigen only: ch02 ch03 ch04 ch07 ch09 ch10 ch12 ch16 ch17 ch18 ch20 ch22 ch23
  src/pinocchio/          + Pinocchio (and qpOASES): ch19 ch21
  src/roboplan/           + roboplan: ch05 ch06 ch08 ch11 ch13 ch14 ch15 ch24
```

## Dependencies

- A C++20 compiler and CMake ≥ 3.22; Eigen 3.
- `pip install roboplan` (0.9) into a venv: its "cmeel" prefix (`<site-packages>/cmeel.prefix`) contains the C++
  libraries and CMake configs of roboplan, Pinocchio, Coal, qpOASES, Eigen. `run_all.sh` defaults to
  `~/.venv-roboplan`; set `ROBOPLAN_PREFIX` otherwise. Binaries get an RPATH (not RUNPATH) to that prefix so that the
  wheel's own libraries find their dependencies.
- ANYmal: set `ANYMAL_URDF` to an ANYmal D URDF; ch19/ch21 skip without it. The book's numbers come from the
  GrandTour configuration with its sensor payload (64.49 kg); other models print different numbers.
- Figures: Python with numpy + matplotlib (`PLOT_PYTHON`, default the same venv).

## Sanitizers

`./run_all.sh --sanitize` builds in `build-asan/` with `-fsanitize=address,undefined -fno-sanitize-recover=all` and
runs everything. Notes:

- `EIGEN_MALLOC_ALREADY_ALIGNED=1` is defined under ASan: Eigen otherwise switches to its own aligned allocator when
  `__SANITIZE_ADDRESS__` is set, and frees matrices allocated inside the uninstrumented Pinocchio library with the
  wrong function (a false heap-buffer-overflow in `~Model`).
- `ASAN_OPTIONS=detect_container_overflow=0` by default, for the same reason (uninstrumented containers).
- Claims about wall-clock time use `check_timed`: printed but not enforced in sanitizer builds (`MC_SANITIZED`),
  because everything runs 5–20× slower; roboplan planners with time budgets then return different results.
- `--tsan` builds with ThreadSanitizer (the demos are single-threaded; useful when you add threads).

## Adding a demo

Put `chNN_name.cpp` in the folder matching its dependencies, `#include <mc/common.hpp>`, print numbers, `check(...)`
each claim, `return done();`. Seed every RNG. Re-run, then quote the numbers in the chapter and its Mirror table.
