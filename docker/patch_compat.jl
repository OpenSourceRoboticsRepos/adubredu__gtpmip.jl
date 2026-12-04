# Only for GTPMIP_SOLVER=gurobi. Image-only patch of /gtpmip/Project.toml (the tracked file
# on the host is untouched): allow Gurobi.jl 1.x (Gurobi 10-13 via Gurobi_jll), since
# Gurobi.jl 0.11 needs a locally installed Gurobi <= 9.5.
p = "/gtpmip/Project.toml"
s = read(p, String)
s2 = replace(s, r"Gurobi = \"0.11\"" => "Gurobi = \"0.11, 1\"")
s2 == s && error("compat entry for Gurobi not found")
write(p, s2)
println("patched Gurobi compat in ", p)
