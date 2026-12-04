# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

`gtpmip` is a Julia package that implements **GTPMIP** (IROS 2022, "Optimal Constrained Task Planning as Mixed Integer Programming"). It takes a task-and-motion planning problem written in **HPD** (Hybrid PDDL: PDDL with continuous inits/goals, continuous preconditions/effects, external constraints and an objective; parsed by [HPD.jl](https://github.com/adubredu/HPD.jl)). It returns a discrete action sequence plus the optimal continuous robot poses for each step.

Pipeline (`solve_hpd(domain, problem; max_levels, has_placement_constraint)` in `src/solvers/hpd_solver.jl`):
1. `HybridFunnelGraphs.create_funnel_graph` (separate repo, [HybridFunnelGraphs.jl](https://github.com/adubredu/HybridFunnelGraphs.jl)) expands a planning graph whose actions are *funnels* (continuous end regions). Expansion continues level by level until the goal fluents appear (up to `max_levels`).
2. The graph is encoded as a MIQP in JuMP and solved with **Gurobi**:
   - binary fluent variables `p[f,t]` and binary action variables `a[i,t]`;
   - continuous robot position `xᵣ[1:2,t]`;
   - init/goal, precondition, effect and mutex constraints;
   - indicator constraints `a => {xᵣ in end_region}`;
   - objective: the sum of squared robot displacements.
3. `render_action` reads the selected action at each level. The function returns `Soln(plan, robot_poses, graph, size)`.

## Layout

- `src/gtpmip.jl`: the module, which exports `solve_hpd` and `pure_symbolic_solve`.
- `src/types.jl`: the `Soln` type.
- `src/solvers/hpd_solver.jl`: the method used in the paper.
- `src/solvers/legacies/`: old experiments. Only `pure_symbolic_gtpmip.jl` is still included.
- `experiments/sim/task1..5`, `experiments/sim/build_l`: block-laying (westbrick) tasks from the paper. Each has a `domain.hpd`/`problem.hpd` pair and a `build_*.jl` script. The scripts animate the plan with the unregistered [westbrick.jl](https://github.com/adubredu/westbrick.jl) visualizer (GIFs in `media/`).
- `experiments/real/`: the real-robot "serve" task, solved with `has_placement_constraint=false`.
- `test/`: ad-hoc scripts, not a real test suite. `runtests.jl` references a non-existent `mitamp` package, and `test/hpd/problem.hpd` lacks the `xbmin/xbmax/...` constants that the current HybridFunnelGraphs needs (`KeyError: :xbmin`).

## Dependencies / gotchas

- HPD.jl and HybridFunnelGraphs.jl are **not registered**, so add them by URL before developing gtpmip.
- `[compat]` pins JuMP 0.23 and Gurobi.jl 0.11 (Gurobi ≤ 9.5). Gurobi needs a license. The size-limited license embedded in the gurobipy pip wheel caps a model at 2000 variables and 2000 constraints, and the 9.5 one expired on 2023-10-25. Gurobi_jll's artifact ships no license.
- All experiment scripts call `using Revise`. Revise is in `[deps]`.

## Docker

```bash
docker build --progress=plain -t osrr/adubredu__gtpmip.jl:demo .
docker run --rm --name osrr_gtpmip osrr/adubredu__gtpmip.jl:demo         # demo, prints [demo] RESULT: PASS|FAIL
docker run --rm --name osrr_gtpmip [-e GTPMIP_TIME_LIMIT=<s>] osrr/adubredu__gtpmip.jl:demo \
    julia /gtpmip/docker/demo.jl <domain.hpd> <problem.hpd> [max_levels] [placement_constraint]
```

- `Dockerfile`: `julia:1.7.3-bullseye` (paper era). `JULIA_PROJECT=/opt/gtpmip_env`.
- `docker/setup_env.jl` builds `/opt/gtpmip_env`. It adds HPD.jl and HybridFunnelGraphs.jl by URL at pinned commits, devs the solver package and `/gtpmip`, and pins JuMP 0.23.
- **Solver.** The code hard-codes `Model(Gurobi.Optimizer)`. Gurobi needs a license: the free pip license only works from gurobipy, and Gurobi_jll ships none. By default (`GTPMIP_SOLVER=scip`) the image therefore devs `docker/GurobiSCIPShim`, a package with Gurobi.jl's name and UUID:
  - its `Optimizer` is an MOI wrapper around SCIP 8 (SCIP.jl 0.11);
  - on `copy_to` it boxes free continuous variables (the robot poses `xᵣ`) into `[-GTPMIP_VAR_BOUND, +GTPMIP_VAR_BOUND]`, default 100. Without this, SCIP finds a plan but its dual bound stays at -1e20, so it never terminates;
  - `Gurobi.LAST[]` keeps the last SCIP model, so the demo can print the status, objective and bound.
- `--build-arg GTPMIP_SOLVER=gurobi` uses real Gurobi.jl instead. `docker/patch_compat.jl` relaxes the Gurobi compat in the image copy of `Project.toml`. You must mount a license; this path is untested.
- `docker/demo.jl` runs two cases and verifies each plan:
  - the paper's real-robot serve task, solved to optimality;
  - `docker/problems/build_l3_problem.hpd` (the first 3 blocks of the westbrick build_l task), with a SCIP limit of 300 s (`BUILD_L3_TIME_LIMIT`).

  The checks are: the plan length equals the number of levels - 1; every goal object is picked and then placed; the poses are finite; the final pose equals the goal. A stricter pick-location check (is the robot within 0.5 m of the object's current position?) is printed as OK or WARN and does not fail the run. The MIQP links levels only through discrete fluents, so it can pick a funnel whose object state comes from another graph branch: in build_l3, pick(b3) happens at (0,2) instead of (-8,-4). The CMD filters out the SoPlex `ELEAVE56` messages.
- No GPU and no ROS. SCIP is far slower than Gurobi on these MIQPs. The paper-size sim tasks (9-30 blocks, about 1000 binaries) find no feasible point within minutes, so they need Gurobi.
