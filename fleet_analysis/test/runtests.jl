using TASOPT
using Test
using TOML

isdefined(Main, :igAR) || include(TASOPT.__TASOPTindices__)
include("../lib/optimization.jl")

@testset verbose = true "fleet_analysis" begin
    include("test_optimization.jl")
    include("test_case_io.jl")
    include("test_optimize_design.jl")
end
