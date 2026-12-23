# Optimize one design case, fly it off-design, save it and add its row to index.csv.
# julia --project=. fleet_analysis/run_case.jl <case.toml> [--resume <case_folder>]

include(joinpath(@__DIR__, "lib", "optimization.jl"))
include(joinpath(@__DIR__, "lib", "offdesign.jl"))

# every key of a case TOML is required, except `start`
const CASE_KEYS = ("baseline", "design_variables", "constraints", "overrides", "optimizer",
    "offdesign")
const OPTIMIZER_KEYS = ("algorithm", "maxeval", "ftol_rel", "design_iter", "checkpoint_every",
    "restart_gain")
const OFFDESIGN_KEYS = ("step_nmi", "ceiling", "load_factor")

function check_keys(table, required, table_name; optional = ())
    for key in keys(table)
        key in required || key in optional || error("Unknown key \"$key\" in $table_name")
    end
    for key in required
        haskey(table, key) || error("Missing key \"$key\" in $table_name")
    end
end

"""
    merge_overrides(baseline_data, overrides) -> Dict

Copy of `baseline_data` with the values of `overrides`, merged table by table. A key that the
baseline does not have is an error.
"""
function merge_overrides(baseline_data::Dict, overrides::Dict; table_name = "")
    data = Dict{String, Any}(baseline_data)
    for (key, value) in overrides
        name = table_name * key
        haskey(data, key) || error("Override \"$name\" is not a key of the baseline")
        data[key] = value isa Dict && data[key] isa Dict ?
            merge_overrides(data[key], value; table_name = name * ".") : value
    end
    return data
end

# One write call: cluster jobs may finish at the same time
function append_index_row(index_file, row)
    buffer = IOBuffer()
    CSV.write(buffer, [row]; writeheader = !isfile(index_file))
    open(io -> write(io, take!(buffer)), index_file, "a")
end

"""
    run_case(case_toml; resume = nothing, outputs_dir = joinpath(@__DIR__, "outputs"),
        figures = true) -> case_dir

Run the case of `case_toml` in a new folder of `outputs_dir` and append its row to
`index.csv` there. Paths in the case TOML are absolute or relative to the folder of this file.
`resume` is the folder of an interrupted run of the same case; its index is in its parent
folder. `figures = false` writes no figures.
"""
function run_case(case_toml; resume = nothing,
        outputs_dir = joinpath(@__DIR__, "outputs"), figures = true)
    case = TOML.parsefile(case_toml)
    check_keys(case, CASE_KEYS, "the case file"; optional = ("start",))
    optimizer, offdesign = case["optimizer"], case["offdesign"]
    check_keys(optimizer, OPTIMIZER_KEYS, "[optimizer]")
    check_keys(offdesign, OFFDESIGN_KEYS, "[offdesign]")

    baseline_file = joinpath(@__DIR__, case["baseline"])
    start_file = haskey(case, "start") ? joinpath(@__DIR__, case["start"]) : nothing
    input_data = merge_overrides(TOML.parsefile(baseline_file), case["overrides"])
    config_files = [name => joinpath(@__DIR__, case[name])
        for name in ("design_variables", "constraints")]

    # the problem is built before the case folder, so that input errors leave no folder
    input_file = joinpath(mktempdir(), "input.toml")
    open(io -> TOML.print(io, input_data), input_file, "w")
    # without the baseline as template, TASOPT takes missing keys from a range-dependent one
    ac = read_aircraft_model(input_file; templatefile = baseline_file)
    problem = build_problem(ac, design_variables(Dict(config_files)["design_variables"], ac),
        constraints(Dict(config_files)["constraints"]); design_iter = optimizer["design_iter"])

    if resume === nothing
        start = start_file === nothing ? nothing : quickload_aircraft(start_file)
        start_time = now(UTC)
        name = case_name(ac, start_time)
        mkpath(outputs_dir)
        case_dir = joinpath(outputs_dir, name)
        mkdir(case_dir)
    else
        case_dir = resume
        # without a trailing separator, which would leave no folder name
        folder = rstrip(abspath(case_dir), '/')
        name, outputs_dir = basename(folder), dirname(folder)
        start_time = parse_case_name(name).start_time
        isfile(joinpath(case_dir, "metadata.toml")) && error("Case $name is already complete")
        checkpoints = [joinpath(case_dir, "checkpoint", file)
            for file in ("best.jld2", "best_marginal.jld2")]
        found = findfirst(isfile, checkpoints)
        found === nothing && error("No checkpoint to resume from in $case_dir")
        for (file, data) in ["input" => input_data;
                [file => TOML.parsefile(path) for (file, path) in config_files]]
            isequal(TOML.parsefile(joinpath(case_dir, "$file.toml")), data) ||
                error("Cannot resume: $file.toml of the case folder differs from the case")
        end
        start = read_checkpoint(checkpoints[found])
    end

    parsed = parse_case_name(name)
    git_commit, _ = git_state()
    # column order of index.csv; results stay empty for a failed run
    row = (case_name = name, status = "failed", reason = "", fuel = parsed.fuel,
        design_range_nmi = ac.parm[imRange, 1] / 1852,
        design_mach = ac.para[iaMach, ipcruise1, 1],
        payload_pax = ac.parm[imWpay, 1] / ac.parm[imWperpax, 1],
        exit_limit = ac.fuselage.cabin.exit_limit, config = parsed.config,
        algorithm = optimizer["algorithm"], return_code = "", evaluations = missing,
        pfei = NaN, MTOW_kg = NaN, OEW_kg = NaN, fuel_kg = NaN, span_m = NaN,
        cruise_altitude_m = NaN, max_altitude_m = NaN, above_ceiling = missing,
        active_constraints = "",
        design_variables = join((v.name for v in problem.design_variables), ';'),
        start_file = something(start_file, ""), git_commit = git_commit)
    index_file = joinpath(outputs_dir, "index.csv")

    try
        case_file(file) = joinpath(case_dir, file)
        history_file = case_file("history.csv")
        if resume === nothing
            cp(input_file, case_file("input.toml"))
            for (file, path) in config_files
                cp(path, case_file("$file.toml"))
            end
        elseif isfile(history_file)
            # a killed job can leave a partial last line
            content = read(history_file)
            complete = something(findlast(==(UInt8('\n')), content), 0)
            open(io -> truncate(io, complete), history_file, "r+")
        end

        result = optimize_design(problem; algorithm = Symbol(optimizer["algorithm"]),
            maxeval = optimizer["maxeval"], ftol_rel = optimizer["ftol_rel"], start,
            history_file, checkpoint_dir = case_file("checkpoint"),
            checkpoint_every = optimizer["checkpoint_every"],
            restart_gain = optimizer["restart_gain"])
        row = merge(row, (return_code = String(result.return_code),
            evaluations = result.evaluations))

        if result.model === nothing
            last_message = isempty(result.history) ? "" : result.history[end].message
            row = merge(row, (reason = "no converged design; last: $last_message",))
        else
            payload_N = offdesign["load_factor"] * ac.fuselage.cabin.exit_limit *
                ac.parm[imWperpax, 1]
            offdesign_rows = offdesign_sweep(result.model; step_nmi = offdesign["step_nmi"],
                ceiling = offdesign["ceiling"], payload_N)
            save_case(case_dir, problem, result, offdesign_rows;
                baseline_toml = baseline_file, constraints_toml = case_file("constraints.toml"),
                start_time, start_file, figures, ceiling = offdesign["ceiling"],
                wall_time_s = sum(CSV.File(history_file).eval_time_s),
                settings = filter(p -> first(p) != "design_iter", optimizer))

            model, best = result.model, result.best
            max_altitude_m = maximum(model.para[iaalt, :, 1])
            checked = collect(zip(problem.constraints, best.constraint_values))
            row = merge(row, (
                status = best.feasible ? "feasible" : "infeasible",
                reason = join((c.name for (c, g) in checked if g > c.tolerance), ';'),
                pfei = best.pfei,
                MTOW_kg = model.parg[igWMTO] / TASOPT.gee,
                OEW_kg = (model.parg[igWMTO] - model.parg[igWfuel] - model.parg[igWpay]) /
                    TASOPT.gee,
                fuel_kg = model.parm[imWfuel, 1] / TASOPT.gee,
                span_m = model.wing.layout.span,
                cruise_altitude_m = model.para[iaalt, ipcruise1, 1],
                max_altitude_m = max_altitude_m,
                # the tolerance of the altitude constraint
                above_ceiling = max_altitude_m > offdesign["ceiling"] * (1 + 1e-4),
                active_constraints =
                    join((c.name for (c, g) in checked if constraint_is_active(g)), ';')))
        end
    catch e
        e isa InterruptException && rethrow()
        reason = "$(typeof(e)): $(first(split(sprint(showerror, e), '\n')))"
        append_index_row(index_file, merge(row, (status = "failed", reason = reason)))
        rethrow()
    end
    append_index_row(index_file, row)
    return case_dir
end

if abspath(PROGRAM_FILE) == @__FILE__
    resuming = length(ARGS) == 3 && ARGS[2] == "--resume"
    (length(ARGS) == 1 || resuming) && !startswith(ARGS[1], "-") ||
        error("Usage: julia --project=. fleet_analysis/run_case.jl <case.toml> " *
            "[--resume <case_folder>]")
    case_dir = run_case(ARGS[1]; resume = resuming ? ARGS[3] : nothing)
    folder = rstrip(abspath(case_dir), '/')
    rows = CSV.File(joinpath(dirname(folder), "index.csv"))
    row = last([r for r in rows if r.case_name == basename(folder)])
    println("Case folder: $case_dir\nStatus: $(row.status)\nPFEI: $(row.pfei)")
end
