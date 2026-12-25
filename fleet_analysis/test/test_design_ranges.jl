# Fixtures (case_toml, span_limit_toml, new_outputs_dir, folders, baseline) come from
# test_optimization.jl, test_optimize_design.jl and test_run_case.jl
include("../run_design_ranges.jl")

case_metadata(case_dir) = TOML.parsefile(joinpath(case_dir, "metadata.toml"))

@testset "design range runs start from the previous aircraft" begin
    start_file = joinpath(mktempdir(), "start.jld2")
    quicksave_aircraft(baseline, start_file)
    outputs_dir = new_outputs_dir()
    ranges_km = [3700, 3300]
    # given as a relative path, which run_case would resolve against another folder
    case_dirs = run_design_ranges(case_toml(), relpath(start_file), outputs_dir, ranges_km;
        figures = false)

    @test sort(basename.(case_dirs)) == sort(folders(outputs_dir))
    @test all(dirname(dir) == outputs_dir for dir in case_dirs)
    metadata = case_metadata.(case_dirs)
    @test [m["design_range_nmi"] * 1.852 for m in metadata] ≈ ranges_km
    @test all(m["result"]["feasible"] for m in metadata)
    @test realpath(metadata[1]["start_file"]) == realpath(start_file)
    @test realpath(metadata[2]["start_file"]) ==
          realpath(joinpath(case_dirs[1], "aircraft.jld2"))
end

@testset "design range runs stop after three infeasible ranges" begin
    start_file = joinpath(mktempdir(), "start.jld2")
    quicksave_aircraft(baseline, start_file)
    outputs_dir = new_outputs_dir()
    case = case_toml(limits = span_limit_toml(5.0)) do c
        c["optimizer"]["maxeval"] = 3
    end
    case_dirs = run_design_ranges(case, start_file, outputs_dir,
        [3700, 3600, 3500, 3400, 3300]; figures = false)

    @test length(case_dirs) == length(folders(outputs_dir)) == 3
    metadata = case_metadata.(case_dirs)
    @test !any(m["result"]["feasible"] for m in metadata)
    @test all(realpath(m["start_file"]) == realpath(start_file) for m in metadata)
end
