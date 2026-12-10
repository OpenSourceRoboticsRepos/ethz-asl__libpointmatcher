# CLAUDE.md

## What this is

libpointmatcher: a modular C++ library (Python bindings optional) implementing the Iterative Closest
Point (ICP) algorithm for 2D/3D point cloud registration. Every ICP stage (data filters, matcher,
outlier filters, error minimizer, transformation checkers, inspector, logger) is a pluggable module
configured from YAML.

In OSRR it is the code for the IROS 2022 paper "Gravity-constrained point cloud registration"
(Kubelka, Vaidis, Pomerleau, DOI 10.1109/IROS47612.2022.9981916). The paper's method is the
4-DOF point-to-plane minimizer: `PointToPlaneErrorMinimizer { force4DOF: 1 }`
(`pointmatcher/ErrorMinimizers/PointToPlane.cpp`, the `force4DOF` branches marked `VK:`), which
optimizes only yaw and translation while roll/pitch stay at the prior (for example from an IMU
gravity estimate). Example config: `examples/data/icp_data/force4DOFForPointToPlaneMinimizer.yaml`.

## Build

Dependencies: CMake >= 3.15, Eigen3, Boost (thread, system, program_options, date_time, chrono),
yaml-cpp, libnabo >= 1.1.1 (https://github.com/norlab-ulaval/libnabo).

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=ON
cmake --build build -j3 && sudo cmake --install build
build/utest/utest --path examples/data/
```

Options: `BUILD_EXAMPLES` (ON), `BUILD_EVALUATIONS` (ON), `BUILD_TESTS` (OFF),
`BUILD_PYTHON_MODULE` (OFF, needs pybind11).

## Run

- `build/examples/pmicp [-v] [--config cfg.yaml] ref.vtk reading.vtk`: generic ICP CLI.
- Other examples in `examples/` (icp_simple, align_sequence, build_map, compute_overlap,
  icp_customized, list_modules); Python equivalents in `examples/python/`.
- Sample data in `examples/data/` (car clouds, 3 consecutive lidar scans `cloud.0000*.vtk`,
  `icp_data/*.yaml` configs used by the ICP regression test).

## Architecture

- `pointmatcher/PointMatcher.h`: public API (`PointMatcher<T>`, `DataPoints`, `ICP`, module bases).
- `pointmatcher/{DataPointsFilters,ErrorMinimizers,...}`: module implementations, registered in
  `Registrar.cpp`; parameters documented inline via `ParametersDoc`.
- `pointmatcher/ICP.cpp`: ICP loop, YAML loading.
- `utest/`: gtest suite (bundled gtest in `contrib/gtest`); `utest/ui/icp/GeneralTests.cpp`
  runs every `examples/data/icp_data/*.yaml` and compares to stored reference transforms.
- `python/`: pybind11 bindings (`pypointmatcher`).
- `build_system/`: upstream norlab-build-system docker matrix (needs git submodules, not used here).

## Docker (replication)

Files: `Dockerfile` (Ubuntu 22.04, libnabo 1.1.2 + libpointmatcher built with tests and examples),
`docker/gravity_demo.cpp` + `docker/CMakeLists.txt` (4-DOF vs 6-DOF ICP with known ground truth),
`docker/run_demo.sh` (default command).

```
docker build -t osrr/ethz-asl__libpointmatcher:demo .
docker run --rm osrr/ethz-asl__libpointmatcher:demo
```

The demo runs (1) the full unit test suite, (2) the stock `pmicp` example with the 4-DOF config on
two real scans, (3) `gravity_demo`: three synthetic cases (the reference scan moved by a known
roll/pitch/yaw/translation, subsampled, noisy; initial guess = exact gravity tilt, zero yaw/translation)
registered with 6-DOF and 4-DOF minimizers, plus the real scan pair. Ends with
`[demo] OVERALL RESULT: PASS|FAIL`. CPU only, no downloads.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ethz-asl__libpointmatcher:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ethz-asl__libpointmatcher:demo osrr/ethz-asl__libpointmatcher:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
