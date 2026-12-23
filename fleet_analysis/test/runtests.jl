using TASOPT
using Test
using TOML

isdefined(Main, :igAR) || include(TASOPT.__TASOPTindices__)
include("../lib/optimization.jl")
include("../lib/offdesign.jl")

@testset verbose = true "fleet_analysis" begin
    include("test_optimization.jl")
    include("test_case_io.jl")
    include("test_optimize_design.jl")
    include("test_offdesign.jl")
    include("test_save_case.jl")
end
