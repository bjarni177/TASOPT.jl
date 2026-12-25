using TASOPT
using Test
using TOML

isdefined(Main, :igAR) || include(TASOPT.__TASOPTindices__)
include("../run_case.jl")  # includes the lib files

@testset verbose = true "fleet_analysis" begin
    include("test_optimization.jl")
    include("test_takeoff.jl")
    include("test_case_io.jl")
    include("test_optimize_design.jl")
    include("test_offdesign.jl")
    include("test_save_case.jl")
    include("test_run_case.jl")
    include("test_design_ranges.jl")
end
