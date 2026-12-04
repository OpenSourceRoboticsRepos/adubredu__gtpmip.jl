module Gurobi
# Stand-in for Gurobi.jl: `Gurobi.Optimizer` builds a SCIP optimizer (see ../Project.toml).
#
# gtpmip's robot-position variables xᵣ are free (no bounds). Gurobi copes with that, but in SCIP
# the LP relaxation of the quadratic objective + indicator constraints stays unbounded
# (dual bound -1e20 forever): SCIP finds the plan in seconds but never proves optimality.
# The wrapper below forwards everything to SCIP.Optimizer and, when the model is copied in,
# boxes every free non-binary variable into [-B, B] (B = ENV GTPMIP_VAR_BOUND, default 100;
# the HPD workspaces here are ~10 m, so the optimum is unchanged).
import SCIP
const MOI = SCIP.MOI
const BACKEND = "SCIP (via docker/GurobiSCIPShim)"

struct Optimizer <: MOI.AbstractOptimizer
    inner::SCIP.Optimizer
end

function Optimizer()
    opt = SCIP.Optimizer()
    if haskey(ENV, "GTPMIP_TIME_LIMIT")   # optional wall-clock limit in seconds
        MOI.set(opt, MOI.TimeLimitSec(), parse(Float64, ENV["GTPMIP_TIME_LIMIT"]))
    end
    return Optimizer(opt)
end

MOI.is_empty(o::Optimizer) = MOI.is_empty(o.inner)
MOI.empty!(o::Optimizer) = MOI.empty!(o.inner)
const LAST = Ref{Any}(nothing)   # last solved SCIP.Optimizer (status/objective/bound for the demo)
MOI.optimize!(o::Optimizer) = (LAST[] = o.inner; MOI.optimize!(o.inner))
MOI.supports_incremental_interface(::Optimizer) = false

MOI.supports_constraint(o::Optimizer, F::Type{<:MOI.AbstractFunction}, S::Type{<:MOI.AbstractSet}) =
    MOI.supports_constraint(o.inner, F, S)
MOI.supports_add_constrained_variable(o::Optimizer, S::Type{<:MOI.AbstractScalarSet}) =
    MOI.supports_add_constrained_variable(o.inner, S)
MOI.supports_add_constrained_variables(o::Optimizer, S::Type{<:MOI.AbstractVectorSet}) =
    MOI.supports_add_constrained_variables(o.inner, S)
MOI.supports_add_constrained_variables(o::Optimizer, ::Type{MOI.Reals}) =
    MOI.supports_add_constrained_variables(o.inner, MOI.Reals)
MOI.supports(o::Optimizer, a::Union{MOI.AbstractOptimizerAttribute,MOI.AbstractModelAttribute}) =
    MOI.supports(o.inner, a)
MOI.supports(o::Optimizer, a::MOI.AbstractVariableAttribute, T::Type{MOI.VariableIndex}) =
    MOI.supports(o.inner, a, T)
MOI.supports(o::Optimizer, a::MOI.AbstractConstraintAttribute, T::Type{<:MOI.ConstraintIndex}) =
    MOI.supports(o.inner, a, T)

MOI.get(o::Optimizer, a::Union{MOI.AbstractOptimizerAttribute,MOI.AbstractModelAttribute}) = MOI.get(o.inner, a)
MOI.get(o::Optimizer, a::MOI.AbstractVariableAttribute, i::MOI.VariableIndex) = MOI.get(o.inner, a, i)
MOI.get(o::Optimizer, a::MOI.AbstractVariableAttribute, i::Vector{MOI.VariableIndex}) = MOI.get(o.inner, a, i)
MOI.get(o::Optimizer, a::MOI.AbstractConstraintAttribute, i::MOI.ConstraintIndex) = MOI.get(o.inner, a, i)
MOI.get(o::Optimizer, a::MOI.AbstractConstraintAttribute, i::Vector{<:MOI.ConstraintIndex}) = MOI.get(o.inner, a, i)
MOI.set(o::Optimizer, a::MOI.AbstractOptimizerAttribute, v) = MOI.set(o.inner, a, v)
MOI.set(o::Optimizer, a::MOI.AbstractModelAttribute, v) = MOI.set(o.inner, a, v)

const BOUNDSETS = (MOI.ZeroOne, MOI.Integer, MOI.GreaterThan{Float64}, MOI.LessThan{Float64},
                   MOI.EqualTo{Float64}, MOI.Interval{Float64})

function MOI.copy_to(o::Optimizer, src::MOI.ModelLike)
    idxmap = MOI.copy_to(o.inner, src)
    B = parse(Float64, get(ENV, "GTPMIP_VAR_BOUND", "100"))
    bounded = Set{MOI.VariableIndex}()
    for S in BOUNDSETS
        for ci in MOI.get(src, MOI.ListOfConstraintIndices{MOI.VariableIndex,S}())
            push!(bounded, MOI.get(src, MOI.ConstraintFunction(), ci))
        end
    end
    n = 0
    for vi in MOI.get(src, MOI.ListOfVariableIndices())
        vi in bounded && continue
        MOI.add_constraint(o.inner, idxmap[vi], MOI.Interval(-B, B))
        n += 1
    end
    n > 0 && println("[shim] bounded $n free continuous variables to [-$B, $B]")
    return idxmap
end
end
