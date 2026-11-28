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
| 7 | Opt-in sequential helper calls, cancellation/failure; arrival handled by helper |
| 8 | All required layout/seed executions and final report |

## Refactor scope

Use only the static-input assignment workflow: accept each first valid input,
plan once, publish, optionally execute. No updating/replanning or dynamic-input
invalidation. Keep every PRM edge collision check; A* consumes that validated graph.
Use provided localization, arrival, contact and clock checks rather than duplicating them.

Keep all required topics/figures, bounded reproducible sampling/search,
one-at-a-time helper results, explicit failures and interruption cancellation.
Restart the world/node for a new run. The report records verification evidence.

The fork PR stays a draft. Author/group names and formal course submission remain
deferred; shared environment, examples, public tests and HW01 are not modified.
