# Run one case for a series of design ranges, each started from the last feasible aircraft.
# julia --project=. fleet_analysis/run_design_ranges.jl <case.toml> <start aircraft.jld2>
#     <outputs folder> <first km> <step km> <last km>

# a second include would redefine what run_case.jl defines
isdefined(@__MODULE__, :run_case) || include(joinpath(@__DIR__, "run_case.jl"))

"""
    run_design_ranges(case_toml, start_file, outputs_dir, ranges_km; figures = true,
        max_failures = 3) -> case_dirs

Run the case of `case_toml` in `outputs_dir` for each design range of `ranges_km` [km], in
that order. The first run starts from the aircraft of `start_file`, each later one from that
of the last feasible case. Stops after `max_failures` ranges in a row without a feasible case.
"""
function run_design_ranges(case_toml, start_file, outputs_dir, ranges_km; figures = true,
        max_failures = 3)
    case = TOML.parsefile(case_toml)
    # run_case resolves relative paths against its own folder
    case["start"] = abspath(start_file)
    mission = get!(case["overrides"], "Mission", Dict{String, Any}())
    range_toml = joinpath(mktempdir(), "case.toml")
    case_dirs = String[]
    failures = 0
    for range_km in ranges_km
        mission["range"] = ["$range_km km"]
        open(io -> TOML.print(io, case), range_toml, "w")
        case_dir = run_case(range_toml; outputs_dir, figures)
        push!(case_dirs, case_dir)

        # a run without a converged design has no metadata
        metadata_file = joinpath(case_dir, "metadata.toml")
        result = isfile(metadata_file) ? TOML.parsefile(metadata_file)["result"] : nothing
        feasible = result !== nothing && result["feasible"]
        println("Design range $range_km km: ", feasible ? "feasible" : "not feasible",
            ", PFEI: ", result === nothing ? "none" : result["pfei"])
        flush(stdout)

        if feasible
            case["start"] = abspath(case_dir, "aircraft.jld2")
            failures = 0
        else
            failures += 1
            failures == max_failures && break
        end
    end
    return case_dirs
end

if abspath(PROGRAM_FILE) == @__FILE__
    length(ARGS) == 6 && !startswith(ARGS[1], "-") ||
        error("Usage: julia --project=. fleet_analysis/run_design_ranges.jl <case.toml> " *
            "<start aircraft.jld2> <outputs folder> <first km> <step km> <last km>")
    first_km, step_km, last_km = parse.(Int, ARGS[4:6])
    ranges_km = first_km:step_km:last_km
    isempty(ranges_km) && error("No range from $first_km to $last_km in steps of $step_km km")
    run_design_ranges(ARGS[1], ARGS[2], ARGS[3], ranges_km)
end
