# GTPMIP (Optimal Constrained Task Planning as Mixed Integer Programming, IROS 2022)
# Julia 1.7.3 (paper era) + JuMP 0.23 + HPD.jl + HybridFunnelGraphs.jl (pinned commits).
#
# Solver: the code hard-codes `Model(Gurobi.Optimizer)`, and Gurobi needs a license. The free
# size-limited pip license only works from gurobipy ("PIP license can only be used from
# gurobipy interface"), and Gurobi_jll ships no license. So by default the image devs
# docker/GurobiSCIPShim: a package with Gurobi.jl's name and UUID whose Optimizer is
# SCIP 8 (open source). The paper's MIQP formulation runs unchanged on another solver;
# the shim only boxes the free robot-position variables into [-100, 100]
# (GTPMIP_VAR_BOUND) so that SCIP can bound the quadratic objective and prove optimality.
# With a real Gurobi license:
#   docker build --build-arg GTPMIP_SOLVER=gurobi -t osrr/adubredu__gtpmip.jl:gurobi .
#   docker run --rm -v /path/gurobi.lic:/opt/gurobi.lic:ro -e GRB_LICENSE_FILE=/opt/gurobi.lic \
#       osrr/adubredu__gtpmip.jl:gurobi            (untested: no license available here)
#
# Build:   docker build --progress=plain -t osrr/adubredu__gtpmip.jl:demo .
# Demo:    docker run --rm --name osrr_gtpmip osrr/adubredu__gtpmip.jl:demo
#          (~5-10 min, CPU only: solve_hpd on the paper's real-robot serve task (to optimality)
#           and on a 3-block cut of the westbrick build_l task (SCIP limit 300 s,
#           -e BUILD_L3_TIME_LIMIT=<s>), verifies the plans, prints "[demo] RESULT: PASS|FAIL".
#           The SoPlex "ELEAVE56" messages are filtered out by the CMD.)
# Other:   docker run --rm --name osrr_gtpmip osrr/adubredu__gtpmip.jl:demo \
#              julia /gtpmip/docker/demo.jl <domain.hpd> <problem.hpd> [max_levels] [placement_constraint]
#          (e.g. /gtpmip/experiments/sim/task1/domain.hpd .../problem.hpd 300; optional
#           -e GTPMIP_TIME_LIMIT=<s> limits each SCIP solve)
#          docker run --rm -it --name osrr_gtpmip osrr/adubredu__gtpmip.jl:demo julia   # REPL, `using gtpmip`
FROM julia:1.7.3-bullseye
# (no apt-get: bullseye repos moved to archive.debian.org and nothing extra is needed)

ARG GTPMIP_SOLVER=scip
ENV GTPMIP_SOLVER=${GTPMIP_SOLVER} \
    JULIA_PROJECT=/opt/gtpmip_env \
    JULIA_DEPOT_PATH=/opt/julia_depot

# package sources + env scripts first (cached), the rest (demo, experiments, media) after
COPY Project.toml /gtpmip/
COPY src /gtpmip/src
COPY docker/setup_env.jl docker/patch_compat.jl /gtpmip/docker/
COPY docker/GurobiSCIPShim /gtpmip/docker/GurobiSCIPShim
RUN julia /gtpmip/docker/setup_env.jl
COPY . /gtpmip
WORKDIR /gtpmip

CMD ["bash", "-c", "julia /gtpmip/docker/demo.jl 2>&1 | grep --line-buffered -v ELEAVE56; exit ${PIPESTATUS[0]}"]
