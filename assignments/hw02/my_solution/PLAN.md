# HW02 completed implementation checkpoints

The dedicated `hw02` branch started from course/fork `main`, not HW01.
See [README.md](README.md) for commands and [report.md](report.md) for results.

| Phase | Completed work |
| --- | --- |
| 1 | Build shared environment; readiness, raw-map and movement examples |
| 2 | Package, reliable/transient-local inputs, metadata/coordinate validation |
| 3 | 0.30 m footprint inflation; closed-cell point/full-edge collision checks |
| 4 | Seeded finite PRM, collision-checked Euclidean connections |
| 5 | Own A* on roadmap; complete route/no-path result |
| 6 | Required latched topics and comparison figures |
| 7 | Opt-in sequential helper calls, measured arrival, cancellation/failure |
| 8 | All required layout/seed executions and final report |

## Refactor scope

Consolidate duplicated input/error/output handling and verbose progress logging.
Use provided clock-stall monitoring rather than a second student watchdog.
Trust graphs constructed by our validated PRM instead of supporting arbitrary
external graph formats. Keep complete-route checks and collision safety.

Keep readable modules, existing commands/settings, reproducible graph/path results,
all required topics/figures, explicit errors, cancellation and failure latching.
Validated 85 student/21 supplied tests, exact graph/ROS/figure equivalence, all
required real navigation cases, no-path and safety stops. Source: 870 to 770 lines.

The fork PR stays a draft. Author/group names and formal course submission remain
deferred; shared environment, examples, public tests and HW01 are not modified.
