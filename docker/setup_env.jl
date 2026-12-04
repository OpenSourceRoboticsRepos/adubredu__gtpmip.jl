# Builds the Julia environment /opt/gtpmip_env for gtpmip.
# HPD.jl and HybridFunnelGraphs.jl are not in the General registry -> add them by URL,
# pinned to the last commits of the paper's era (gtpmip HEAD is 2022-07-18).
# GTPMIP_SOLVER=scip   (default) dev the Gurobi->SCIP stand-in in docker/GurobiSCIPShim
# GTPMIP_SOLVER=gurobi real Gurobi.jl (compat relaxed by patch_compat.jl, library from
#                      Gurobi_jll); needs a real license mounted at run time (GRB_LICENSE_FILE)
using Pkg
solver = get(ENV, "GTPMIP_SOLVER", "scip")
Pkg.activate("/opt/gtpmip_env")
Pkg.add([
    PackageSpec(url="https://github.com/adubredu/HPD.jl", rev="90232512809ca49f8504172b3a7ca64e1118160f"),
    PackageSpec(url="https://github.com/adubredu/HybridFunnelGraphs.jl", rev="7df5a90a6564d248d19126ba3c4b699f24cda379"),
])
if solver == "scip"
    Pkg.develop(path="/gtpmip/docker/GurobiSCIPShim")
elseif solver == "gurobi"
    include("/gtpmip/docker/patch_compat.jl")
    Pkg.add("Gurobi")
else
    error("unknown GTPMIP_SOLVER=$solver")
end
Pkg.develop(path="/gtpmip")
Pkg.add(PackageSpec(name="JuMP", version="0.23"))   # = gtpmip [compat]
Pkg.precompile()
Pkg.status()
Pkg.status(["MathOptInterface", "SCIP", "SCIP_jll", "Gurobi_jll"]; mode=PKGMODE_MANIFEST)
