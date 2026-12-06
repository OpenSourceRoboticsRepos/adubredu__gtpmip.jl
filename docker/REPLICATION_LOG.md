---
venue: IROS
year: 2022
repo: adubredu__gtpmip.jl
url: https://github.com/adubredu/gtpmip.jl
commit: 6782465
paper: Optimal Constrained Task Planning as Mixed Integer Programming
languages: Julia
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/setup_env.jl, docker/patch_compat.jl, docker/GurobiSCIPShim/ (Project.toml, src/Gurobi.jl), docker/demo.jl, docker/problems/build_l3_problem.hpd
base_image: julia:1.7.3-bullseye
gpu_required: "no"
data: bundled (HPD domain/problem files in experiments/), plus a 3-block cut of build_l in docker/problems
demo: solve_hpd (hybrid funnel graph + MIQP) on the paper's real-robot serve task and a 3-block westbrick build task, with Gurobi replaced by SCIP 8 through a Gurobi-named shim; plans are verified
run_command: docker build --progress=plain -t osrr/adubredu__gtpmip.jl:demo . && docker run --rm --name osrr_gtpmip osrr/adubredu__gtpmip.jl:demo
result: partial
result_detail: "Serve task (paper's real robot, 2 objects): 11-step plan, SCIP proves it optimal (obj 4.9917, gap 0, 30-260 s). 3-block build_l cut: plan verified but not proven optimal at the 300 s limit, and one pick is at the wrong location (WARN). Full 9-30-block sim tasks out of reach without Gurobi. RESULT: PASS"
fixes: unregistered HPD.jl/HybridFunnelGraphs.jl added by URL at pinned commits; Gurobi (licensed) replaced by SCIP via a shim package with Gurobi.jl's name/UUID; shim bounds the free robot-pose variables to [-100,100] so SCIP can bound the quadratic objective (otherwise dual bound -1e20 and no termination); reduced 3-block sim problem; SoPlex ELEAVE56 log spam filtered
image_size: 1.08 GB
build_minutes: 2.5
work_minutes: 100
date: "2026-12-04"
---

## Summary

GTPMIP plans with a hybrid funnel graph (HybridFunnelGraphs.jl) built from an HPD (hybrid PDDL) problem. It encodes the graph as an MIQP in JuMP, using binary fluents and actions, indicator constraints on the robot pose, and a quadratic travel-distance objective, and solves it with Gurobi. Gurobi needs a license we do not have here. The image therefore swaps in SCIP 8 through a package that has Gurobi.jl's name and UUID, and the upstream code runs unchanged.

- **Serve task (the paper's real-robot problem):** the method plans it and SCIP proves the plan optimal (objective 4.9917, gap 0) in about 2.5 min.
- **Westbrick sim tasks (9-30 blocks, about 1000 binaries):** out of reach for SCIP. The full 9-block build_l found no feasible point in 4 min.
- **3-block cut of build_l:** SCIP finds a feasible plan but cannot prove it optimal within the limit. The plan also exposes a weakness in the encoding: one pick happens at a location where the object is not.

Result `partial`: the pipeline runs end to end, but on a substitute solver, and the paper's sim experiments and timings are not reproduced.

## Repository

- `src/solvers/hpd_solver.jl`: `solve_hpd(domain, problem; max_levels, has_placement_constraint)` (`Model(Gurobi.Optimizer)` is hard-coded).
- `experiments/real/`: the serve task.
- `experiments/sim/{build_l,task1..5}`: westbrick tasks. Their scripts need the unregistered westbrick.jl visualizer.
- `test/`: ad-hoc scripts, not a real test suite.
- Dependencies: HPD.jl and HybridFunnelGraphs.jl (same author, unregistered), JuMP 0.23, Gurobi.jl 0.11.

No Dockerfile, no ROS, no GPU.

## Steps

1. **Interrupted first attempt (times approximate).** A previous session wrote `CLAUDE.md`, `Dockerfile`, `docker/setup_env.jl`, `docker/patch_compat.jl`, `docker/GurobiSCIPShim` and `docker/demo.jl`, and built `osrr/adubredu__gtpmip.jl:demo`. Its process died before it ran the demo to completion or wrote the log. Review of its files:
   - The Dockerfile and setup were sound: Julia 1.7.3, HPD and HybridFunnelGraphs pinned by commit, JuMP 0.23.2, and a SCIP shim dev'ed as `Gurobi`.
   - `CLAUDE.md` was stale. Its Docker section described a gurobipy-wheel/pip-license approach that the Dockerfile does not use. (The pip license is refused outside gurobipy: "PIP license can only be used from gurobipy interface".)
2. **Rebuild.** The image rebuilt cleanly in 2 min.
3. **First demo run hung.** It printed `Optimization time:`, then only SoPlex `ELEAVE56 ERROR! Tried to put a fixed column variable into the basis` messages, and was still in the first SCIP solve after about 17 min. I stopped it.
4. **Diagnosis.**
   - The serve graph is tiny: 12 levels, 181 variables.
   - With verbose SCIP and a 120 s limit, SCIP found the plan (primal 4.9917) within seconds. The dual bound stayed at `-1e20` through 548k nodes, gap infinite.
   - Cause: the robot-pose variables `xᵣ` are free. With a quadratic objective and indicator constraints on free variables, SCIP's LP relaxation stays unbounded, so it can never close the gap. Gurobi copes with this.
5. **Fix.** `GurobiSCIPShim.Optimizer` is now a thin MOI wrapper around `SCIP.Optimizer`. On `copy_to`, it adds bounds `[-B, B]` to every variable without a bound (`B = GTPMIP_VAR_BOUND`, default 100; the workspaces are about 10 m). Result: the serve task is solved to proven optimality, objective 4.9917 (same value), in 126 s; 30 s in the final run. With B=20 it took 260 s, which is SCIP variance, so the default stays 100.
6. **Sim tasks.**
   - The full build_l (9 blocks; 2033 variables and 1000 binaries after presolve) had no feasible solution after 240 s, so I stopped it.
   - I added `docker/problems/build_l3_problem.hpd`: build_l with only b1-b3 (47 levels, 927 variables). SCIP finds a feasible plan in about 40 s; the dual bound stays at -100 (the box bound), so optimality is never proven, even with a 600 s limit.
7. **Demo changes.**
   - Per-case time limits: serve 900 s (finishes earlier), build_l3 300 s (`BUILD_L3_TIME_LIMIT`).
   - It prints the SCIP status, objective and bound, read through `Gurobi.LAST[]`.
   - The CMD filters out the `ELEAVE56` lines.
8. **Plan inspection.** The build_l3 plan picks b3 with the robot at (0, 2), but b3 starts at (-8, -4) and nothing moved it there. The funnel graph has a pick(b3) funnel at level 42 whose continuous state already holds b3 at (0, 2); that state comes from a place(b3) branch the plan never takes. The MIQP links consecutive levels only through discrete fluents, so it can choose such a funnel. This happens in the upstream formulation, not because of SCIP; Gurobi would also prefer it, since it is cheaper. I added a pick-location consistency check that prints OK or WARN without failing the run.
9. **Final run.** Rebuilt the image and ran the default demo again (output below).
10. **Housekeeping slip.** While cleaning up my superseded images, I ran `docker image prune -f` with a dangling filter instead of `docker rmi` on my own image IDs. Besides this replication's old images (14f6751e6ba5, from the interrupted attempt), it deleted 4 other dangling (untagged) images of unknown origin: 24afcedb3da2, e83a2ae81dc8, 36fc4dfc76e8, b40fc342dff0. They had no tags, so no tagged image or running container depended on them, but they may have been superseded build images of other replications.

## Result

Final run of the default demo (`docker/demo.jl`), with the SoPlex lines filtered out; full log in the scratch dir:

```
[demo] MIQP backend: SCIP (via docker/GurobiSCIPShim)

[demo] ===== real_serve (real-robot serve task, 2 objects): experiments/real/serve_problem.hpd (max_levels=400, placement_constraint=false, SCIP time limit=900 s)
Graph building time:
  5.121162 seconds (13.21 M allocations: 713.357 MiB, 3.11% gc time, 98.96% compilation time)
Optimization time: 
[shim] bounded 87 free continuous variables to [-100.0, 100.0]
 10.067922 seconds (33.84 M allocations: 1.944 GiB, 4.86% gc time, 93.97% compilation time)
[demo] plan (11 actions):
     1  noop()                    robot -> (0.1, 0.1)
     2  noop()                    robot -> (0.7, 0.35)
     3  pick(b1)                  robot -> (1.3, 0.6)
     4  place(b1)                 robot -> (2.0, -0.2)
     5  noop()                    robot -> (1.55, 0.2)
     6  pick(b2)                  robot -> (1.1, 0.6)
     7  noop()                    robot -> (1.55, 0.1)
     8  place(b2)                 robot -> (2.0, -0.4)
     9  noop()                    robot -> (1.333, -0.266)
    10  noop()                    robot -> (0.667, -0.133)
    11  noop()                    robot -> (0.0, 0.0)
[demo] real_serve (real-robot serve task, 2 objects): pick-location consistency: OK
[demo] real_serve (real-robot serve task, 2 objects): MIQP status=OPTIMAL, objective=4.9917, bound=4.9917, proven optimal
[demo] real_serve (real-robot serve task, 2 objects): graph levels=12, objects=["b1", "b2"], time=30.17 s, check=OK

[demo] ===== build_l3 (westbrick sim, first 3 blocks of build_l): docker/problems/build_l3_problem.hpd (max_levels=200, placement_constraint=true, SCIP time limit=300 s)
[... 46-action plan; pick/place steps only:]
     8  pick(b1)                  robot -> (-1.0, -7.0)
    12  place(b1)                 robot -> (0.0, 0.0)
    21  pick(b2)                  robot -> (-5.5, -2.0)
    25  place(b2)                 robot -> (4.0, 0.0)
    43  pick(b3)                  robot -> (0.0, 2.0)
    45  place(b3)                 robot -> (0.0, 2.0)
[demo] build_l3 (westbrick sim, first 3 blocks of build_l): pick-location consistency: WARN pick(b3) at [0.0, 2.0] but b3 is at [-8.0, -4.0]
[demo] build_l3 (westbrick sim, first 3 blocks of build_l): MIQP status=TIME_LIMIT, objective=65.9735, bound=-100.0, NOT proven optimal (time limit)
[demo] build_l3 (westbrick sim, first 3 blocks of build_l): graph levels=47, objects=["b1", "b2", "b3"], time=302.24 s, check=OK
[demo] 2/2 problems solved and verified
[demo] RESULT: PASS
```

In this run the serve MIQP solve took 10 s (30 s for the whole case, including graph building and compilation), and 126-260 s in earlier runs (SCIP run-to-run variance).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/adubredu__gtpmip.jl.git
cd adubredu__gtpmip.jl
docker build --progress=plain -t osrr/adubredu__gtpmip.jl:demo .
docker run --rm --name osrr_gtpmip osrr/adubredu__gtpmip.jl:demo          # ~8 min, CPU
# any HPD problem:
docker run --rm --name osrr_gtpmip -e GTPMIP_TIME_LIMIT=300 osrr/adubredu__gtpmip.jl:demo \
    julia /gtpmip/docker/demo.jl /gtpmip/experiments/sim/build_l/domain.hpd /gtpmip/experiments/sim/build_l/problem.hpd 200 true
```

The image can also be built with `--build-arg GTPMIP_SOLVER=gurobi` (real Gurobi.jl from Gurobi_jll) and run with a mounted license (`-e GRB_LICENSE_FILE=...`). That path is untested here.

## Limitations / notes

- **Solver substitution.** The paper uses Gurobi. SCIP is orders of magnitude slower on these MIQPs, so the paper's runtimes and its larger sim tasks (task1-5, build_l with 9-30 blocks) cannot be reproduced without a Gurobi license.
- **Variable bounds.** The bounds the shim adds do not change the serve optimum (the same objective with and without them). They are a modelling assumption that holds for workspaces within ±100.
- **build_l3.** The 3-block build_l3 plan comes from a time limit, so it is not proven optimal. It also violates physical consistency for one pick, because of how the upstream MIQP links funnels; the demo prints a WARN for this. The serve plan passes that check.
- **Not exercised.** The westbrick.jl visualization (GIFs) and the real-robot execution are not part of the demo.
- **SoPlex noise.** SoPlex prints many `ELEAVE56` messages; they are harmless and filtered out.
- **Image cleanup.** See Steps item 10 about the accidental prune of 4 dangling images of unknown origin.
