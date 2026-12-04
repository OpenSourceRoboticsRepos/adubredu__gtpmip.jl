# Headless GTPMIP demo: solve bundled HPD problems with solve_hpd (hybrid funnel graph +
# MIQP in Gurobi) and check the returned plans.
#
#   julia docker/demo.jl                                  # default problem set (below)
#   julia docker/demo.jl <domain.hpd> <problem.hpd> [max_levels] [placement_constraint=true]
#
# Per-case SCIP time limit: 4th/5th tuple entries below (or ENV GTPMIP_TIME_LIMIT for custom runs).
# A plan found at the time limit still passes the checks, but is reported as not proven optimal.
#
# Checks per problem: solve_hpd returns, plan length == graph levels - 1, every goal object has
# a pick and a later place/stock action, robot poses are finite and the last pose equals the
# continuous goal (xr, yr). Prints "[demo] RESULT: PASS|FAIL" and exits 0|1.
using gtpmip
using JuMP, Gurobi
println("[demo] MIQP backend: ", isdefined(Gurobi, :BACKEND) ? Gurobi.BACKEND : "Gurobi")
using HybridFunnelGraphs

const ROOT = normpath(joinpath(dirname(pathof(gtpmip)), ".."))

function check(sol, problem_file)
    plan = sol.plan
    ok = true
    msgs = String[]
    if length(plan) != sol.graph.num_levels - 1
        ok = false; push!(msgs, "plan length $(length(plan)) != levels-1 $(sol.graph.num_levels - 1)")
    end
    goals = sol.graph.goalprops[:discrete]
    objs = Set{String}()
    for g in goals
        s = string(g)
        m = match(r"\((\w+)\)$", s)
        startswith(s, "handempty") && continue
        m === nothing || push!(objs, m.captures[1])
    end
    for o in objs
        ip = findfirst(a -> a[1] == :pick && occursin(o, string(a[2])), plan)
        iq = findlast(a -> a[1] in (:place, :stock, :throw) && occursin(o, string(a[2])), plan)
        if ip === nothing || iq === nothing || iq < ip
            ok = false; push!(msgs, "object $o: pick at $ip, place at $iq")
        end
    end
    if !all(p -> all(isfinite, p), sol.robot_poses)
        ok = false; push!(msgs, "non-finite robot pose")
    end
    gx = sol.graph.goalprops[:continuous][:xr]; gy = sol.graph.goalprops[:continuous][:yr]
    last = sol.robot_poses[end]
    if abs(last[1] - gx) > 1e-4 || abs(last[2] - gy) > 1e-4
        ok = false; push!(msgs, "final pose $(last) != goal ($gx, $gy)")
    end
    return ok, objs, msgs
end

# Extra (stricter than the paper): each pick must happen within 0.5 m of the object's current
# position (initial pose, or the robot pose of its last place). Reported as WARN, not a failure:
# the MIQP only links levels through discrete fluents, so it may pick a funnel whose continuous
# object state comes from another graph branch.
function pick_consistency(sol)
    inits = sol.graph.initprops[:continuous][1]
    pos = Dict{String,Vector{Float64}}()
    bad = String[]
    for (a, pose) in zip(sol.plan, sol.robot_poses)
        a[1] in (:pick, :place, :stock) || continue
        o = string(a[2][1])
        p = get!(pos, o, [Float64(inits[Symbol("x" * o)]), Float64(inits[Symbol("y" * o)])])
        if a[1] == :pick
            d = hypot(pose[1] - p[1], pose[2] - p[2])
            d > 0.5 + 1e-6 && push!(bad, "pick($o) at $(round.(pose; digits=2)) but $o is at $(round.(p; digits=2))")
        else
            pos[o] = [pose[1], pose[2]]
        end
    end
    return bad
end

function run_case(name, dom, prob, levels, placement, tlimit=nothing)
    tlimit === nothing ? delete!(ENV, "GTPMIP_TIME_LIMIT") : (ENV["GTPMIP_TIME_LIMIT"] = string(tlimit))
    println("\n[demo] ===== $name: $(relpath(prob, ROOT)) (max_levels=$levels, placement_constraint=$placement",
            tlimit === nothing ? "" : ", SCIP time limit=$(tlimit) s", ")")
    t = @elapsed sol = solve_hpd(dom, prob; max_levels=levels, has_placement_constraint=placement)
    println("[demo] plan ($(sol.size) actions):")
    for (i, (a, pose)) in enumerate(zip(sol.plan, sol.robot_poses))
        params = join(string.(a[2]), ",")
        println("   $(lpad(i, 3))  $(rpad(string(a[1]) * "(" * params * ")", 24))  robot -> (",
                round(pose[1]; digits=3), ", ", round(pose[2]; digits=3), ")")
    end
    ok, objs, msgs = check(sol, prob)
    bad = pick_consistency(sol)
    println("[demo] $name: pick-location consistency: ", isempty(bad) ? "OK" : "WARN " * join(bad, "; "))
    if isdefined(Gurobi, :LAST) && Gurobi.LAST[] !== nothing
        o = Gurobi.LAST[]; M = Gurobi.MOI
        st = M.get(o, M.TerminationStatus())
        obj = M.get(o, M.ObjectiveValue()); bnd = M.get(o, M.ObjectiveBound())
        println("[demo] $name: MIQP status=$st, objective=$(round(obj; digits=4)), bound=$(round(bnd; digits=4)), ",
                st == M.OPTIMAL ? "proven optimal" : "NOT proven optimal (time limit)")
    end
    println("[demo] $name: graph levels=$(sol.graph.num_levels), objects=$(sort(collect(objs))), ",
            "time=$(round(t; digits=2)) s, check=", ok ? "OK" : "FAILED " * join(msgs, "; "))
    return ok
end

cases = if length(ARGS) >= 2
    [("custom", abspath(ARGS[1]), abspath(ARGS[2]),
      length(ARGS) >= 3 ? parse(Int, ARGS[3]) : 200,
      length(ARGS) >= 4 ? parse(Bool, ARGS[4]) : true,
      haskey(ENV, "GTPMIP_TIME_LIMIT") ? parse(Float64, ENV["GTPMIP_TIME_LIMIT"]) : nothing)]
else
    [("real_serve (real-robot serve task, 2 objects)", joinpath(ROOT, "experiments/real/domain.hpd"),
      joinpath(ROOT, "experiments/real/serve_problem.hpd"), 400, false, 900),
     ("build_l3 (westbrick sim, first 3 blocks of build_l)", joinpath(ROOT, "experiments/sim/build_l/domain.hpd"),
      joinpath(ROOT, "docker/problems/build_l3_problem.hpd"), 200, true, parse(Int, get(ENV, "BUILD_L3_TIME_LIMIT", "300")))]
end

results = Bool[]
for c in cases
    ok = try
        run_case(c...)
    catch e
        println("[demo] $(c[1]): ERROR ", sprint(showerror, e)[1:min(end, 2000)])
        false
    end
    push!(results, ok)
end
println("\n[demo] $(count(results))/$(length(results)) problems solved and verified")
println("[demo] RESULT: ", all(results) ? "PASS" : "FAIL")
exit(all(results) ? 0 : 1)
