# Robot Routing Lab

**Deterministic C++20 path planning, reservations and telemetry.**

An offline occupancy-grid simulator that compares BFS and A*, models time-indexed route reservations, and executes synthetic routes with integer energy accounting and deterministic fault injection.

[Interactive route replay](https://abdihersii.github.io/robot-routing-lab/) · [Planner](core.hpp) · [Simulation](fleet_sim.hpp) · [Tests](test.cpp)


![Verified browser report](docs/preview.png)

## Run locally

Requires a C++20 compiler and Make; Python 3 regenerates the browser report.

```sh
make test
make
./build/demo --astar < sample.txt
./build/demo --simulate --astar < sample-visual.txt
./build/demo --simulate --astar < sample-visual-fault.txt
make data
python3 -m http.server 8080 --bind 127.0.0.1 --directory docs
```

The browser replays actual JSONL events from the C++ CLI, not a JavaScript reimplementation. The visual example is a single-robot trace on a synthetic 12 × 18 grid.

## Architecture

```mermaid
flowchart LR
  A[Occupancy grid] --> B[BFS or A*]
  C[Time-indexed reservations] --> B
  B --> D[Deterministic route]
  D --> E[Battery and fault simulation]
  E --> F[JSONL telemetry]
  F --> G[Browser replay]
```

The reservation table rejects same-cell conflicts and opposite-direction edge swaps. It holds a goal until the configured horizon and accepts only valid planned routes for the same map. It is not a global fleet optimizer. Tests cover shortest-path agreement, blocked maps, conflicting reservations, repeated routes, energy exhaustion, fault timing and deterministic telemetry.

## Verification

Strict C++20 builds and the assertion suite pass on macOS ARM64. The browser report was checked in Chromium at desktop and mobile widths, including scenario controls where applicable. These are local development checks, not a safety certification.

## Boundaries

No real robots, physical control path, sensor input, dynamic obstacle handling, live telemetry, calibrated energy model or certified collision avoidance. This is a self-contained algorithm and simulation release, not a deployed commercial control system. MIT license.
