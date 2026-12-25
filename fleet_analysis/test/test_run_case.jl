# Fixtures (baseline, edited_toml, variables_toml, read_history, case_files, ...) come from
# test_optimization.jl, test_optimize_design.jl and test_save_case.jl
fleet_dir = dirname(config_dir)
baseline_data = TOML.parsefile(baseline_toml)
case_variables = ["wing_aspect_ratio", "wing_sweep"]
case_variables_toml =
    edited_toml(s -> filter!(d -> d["name"] in case_variables, s), variables_toml)
index_columns = [:case_name, :status, :reason, :fuel, :design_range_nmi, :design_mach,
    :payload_pax, :exit_limit, :config, :algorithm, :return_code, :evaluations, :pfei,
    :MTOW_kg, :OEW_kg, :fuel_kg, :span_m, :cruise_altitude_m, :max_altitude_m,
    :above_ceiling, :active_constraints, :design_variables, :start_file, :git_commit]
result_index_columns = [:pfei, :MTOW_kg, :OEW_kg, :fuel_kg, :span_m, :cruise_altitude_m,
    :max_altitude_m]
input_files = ["input.toml", "design_variables.toml", "constraints.toml"]

# CSV reads an empty field as missing
text(value) = ismissing(value) ? "" : string(value)
blank(value) = ismissing(value) || (value isa Real && isnan(value))

# Cheap case TOML with `edit!` applied
function case_toml(edit! = identity; limits = span_limit_toml(40.0), range_nmi = 2000)
    case = Dict{String, Any}(
        "baseline" => "config/baseline_jetA.toml",  # relative to the fleet_analysis folder
        "design_variables" => case_variables_toml,
        "constraints" => limits,
        "overrides" => Dict{String, Any}("Mission" =>
            Dict{String, Any}("range" => ["$range_nmi.0 nmi"])),
        "optimizer" => Dict{String, Any}("algorithm" => "LN_NELDERMEAD", "maxeval" => 6,
            "ftol_rel" => 1e-6, "design_iter" => 50, "checkpoint_every" => 250),
        "offdesign" => Dict{String, Any}("step_nmi" => 3000, "ceiling" => 12496.8,
            "load_factor" => 0.8))
    edit!(case)
    path = joinpath(mktempdir(), "case.toml")
    open(io -> TOML.print(io, case), path, "w")
    return path
end

new_outputs_dir() = joinpath(mktempdir(), "outputs")
read_index(outputs_dir) = collect(CSV.File(joinpath(outputs_dir, "index.csv")))
folders(dir) = isdir(dir) ? filter(name -> isdir(joinpath(dir, name)), readdir(dir)) : String[]
thrown(f) = try f(); nothing catch e; e end

# Folder of a job killed during the optimization: no metadata, partial last history line
function interrupted_case(finished_dir, name)
    outputs_dir = new_outputs_dir()
    case_dir = joinpath(outputs_dir, name)
    mkpath(case_dir)
    for file in [input_files; "history.csv"; "checkpoint"]
        cp(joinpath(finished_dir, file), joinpath(case_dir, file))
    end
    cp(joinpath(dirname(finished_dir), "index.csv"), joinpath(outputs_dir, "index.csv"))
    open(io -> print(io, "7,0.93"), joinpath(case_dir, "history.csv"), "a")
    return case_dir
end

# Index row of a run that ended with a saved design, against metadata and the saved aircraft
function expect_index_row(row, case_dir)
    meta = TOML.parsefile(joinpath(case_dir, "metadata.toml"))
    ac = quickload_aircraft(joinpath(case_dir, "aircraft.jld2"))
    parsed = parse_case_name(basename(case_dir))
    gee = TASOPT.gee

    @test row.case_name == basename(case_dir) == meta["case_name"]
    @test row.fuel == parsed.fuel
    @test row.config == parsed.config
    @test row.design_range_nmi ≈ meta["design_range_nmi"]
    @test row.design_mach ≈ meta["design_mach"]
    @test row.payload_pax ≈ meta["payload_pax"]
    @test row.exit_limit ≈ meta["exit_limit"]
    @test row.algorithm == meta["optimizer"]["algorithm"]
    @test row.return_code == meta["result"]["return_code"]
    @test row.evaluations == meta["result"]["evaluations"]
    @test row.pfei ≈ meta["result"]["pfei"]
    @test row.MTOW_kg ≈ ac.parg[igWMTO] / gee
    @test row.OEW_kg ≈ (ac.parg[igWMTO] - ac.parg[igWfuel] - ac.parg[igWpay]) / gee
    @test row.fuel_kg ≈ ac.parm[imWfuel, 1] / gee
    @test row.span_m ≈ ac.wing.layout.span
    @test row.cruise_altitude_m ≈ ac.para[iaalt, ipcruise1, 1]
    @test row.max_altitude_m ≈ maximum(ac.para[iaalt, :, 1])
    @test split(text(row.active_constraints), ';'; keepempty = false) ==
          [c["name"] for c in meta["constraint"] if c["active"]]
    @test split(row.design_variables, ';') == [v["name"] for v in meta["design_variable"]]
    @test text(row.start_file) == meta["start_file"]
    @test row.git_commit == meta["git_commit"]
end

complete_case = case_toml()
complete_dir = Ref("")

@testset "complete run" begin
    outputs_dir = new_outputs_dir()  # does not exist yet
    case_dir = run_case(complete_case; outputs_dir, figures = false)
    complete_dir[] = case_dir

    @test dirname(case_dir) == outputs_dir
    @test folders(outputs_dir) == [basename(case_dir)]
    parsed = parse_case_name(basename(case_dir))
    @test (parsed.fuel, parsed.pax, parsed.range_nmi) == ("JetA", 190, 2000)
    @test sort(readdir(case_dir)) == sort([case_files; input_files; "checkpoint"])
    @test isfile(joinpath(case_dir, "checkpoint", "best.jld2"))

    expected_input = deepcopy(baseline_data)
    expected_input["Mission"]["range"] = ["2000.0 nmi"]
    @test TOML.parsefile(joinpath(case_dir, "input.toml")) == expected_input
    @test TOML.parsefile(joinpath(case_dir, "design_variables.toml")) ==
          TOML.parsefile(case_variables_toml)
    @test TOML.parsefile(joinpath(case_dir, "constraints.toml")) ==
          TOML.parsefile(TOML.parsefile(complete_case)["constraints"])

    meta = TOML.parsefile(joinpath(case_dir, "metadata.toml"))
    @test DateTime(meta["start_time"]) - parsed.start_time < Second(1)
    @test meta["wall_time_s"] ≈
          sum(r.eval_time_s for r in read_history(joinpath(case_dir, "history.csv")))
    @test abspath(meta["baseline_toml"]) == abspath(baseline_toml)
    @test meta["start_file"] == ""
    @test meta["optimizer"] == TOML.parsefile(complete_case)["optimizer"]

    row = only(read_index(outputs_dir))
    @test propertynames(row) == index_columns
    @test row.status == "feasible"
    @test text(row.reason) == ""
    sweep = CSV.File(joinpath(case_dir, "offdesign.csv"))
    @test all(r.payload_N ≈ 0.8 * meta["payload_N"] for r in sweep)  # 152 of 190 pax
    @test row.above_ceiling == false
    @test all(r.max_altitude_m <= 12496.8 + 0.1 for r in sweep if r.converged)
    expect_index_row(row, case_dir)
end

@testset "overrides merged into the baseline" begin
    data = deepcopy(baseline_data)
    merged = merge_overrides(data, Dict("Mission" => Dict("exit_limit" => 200,
        "Cruise" => Dict("cruise_mach" => 0.78))))
    expected = deepcopy(baseline_data)
    expected["Mission"]["exit_limit"] = 200
    expected["Mission"]["Cruise"]["cruise_mach"] = 0.78
    @test merged == expected

    input = joinpath(mktempdir(), "input.toml")
    open(io -> TOML.print(io, merged), input, "w")
    ac = read_aircraft_model(input; templatefile = baseline_toml)
    @test ac.fuselage.seat.W ≈ baseline.fuselage.seat.W * 200 / 190
end

@testset "invalid case files leave no folder" begin
    # edit of the case => text the error must contain
    invalid = [
        (c -> c["overrides"]["Mission"]["rnage"] = 1.0) => "Mission.rnage",
        (c -> c["overrides"]["Mission"]["Cruise"] = Dict("cruise_mac" => 0.8)) =>
            "Mission.Cruise.cruise_mac",
        (c -> c["desing_variables"] = "x") => "desing_variables",
        (c -> c["optimizer"]["max_eval"] = 3) => "max_eval",
        (c -> c["offdesign"]["step"] = 3) => "step",
        (c -> c["optimizer"]["restart_gain"] = 1e-3) => "restart_gain",
    ]
    for (edit!, name) in invalid
        outputs_dir = new_outputs_dir()
        err = thrown(() -> run_case(case_toml(edit!); outputs_dir, figures = false))
        @test err isa ErrorException && occursin(name, err.msg)
        @test isempty(folders(outputs_dir))
        @test !isfile(joinpath(outputs_dir, "index.csv"))
    end

    # no defaults: every key except start is required
    for edit! in (c -> delete!(c, "constraints"), c -> delete!(c["optimizer"], "maxeval"),
            c -> delete!(c["offdesign"], "ceiling"))
        outputs_dir = new_outputs_dir()
        err = thrown(() -> run_case(case_toml(edit!); outputs_dir, figures = false))
        @test err isa Union{ErrorException, KeyError}
        @test isempty(folders(outputs_dir))
    end
end

@testset "warm start and infeasible result" begin
    start = deepcopy(baseline)
    start.wing.layout.AR = 9.0
    start.wing.layout.sweep = 27.0
    start.parm[imRange, 1] = 1000 * 1852
    start_file = joinpath(mktempdir(), "start.jld2")
    quicksave_aircraft(start, start_file)
    case = case_toml(limits = span_limit_toml(5.0)) do c
        c["start"] = start_file
        c["optimizer"]["maxeval"] = 3
        c["offdesign"]["ceiling"] = 9000.0  # below the design cruise altitude
    end
    outputs_dir = new_outputs_dir()
    case_dir = run_case(case; outputs_dir, figures = false)

    problem = build_problem(
        read_aircraft_model(joinpath(case_dir, "input.toml"); templatefile = baseline_toml),
        design_variables(case_variables_toml, baseline), constraints(span_limit_toml(5.0)))
    first_row = read_history(joinpath(case_dir, "history.csv"))[1]
    @test row_x(problem, first_row) ≈ [9.0, 27.0]
    @test first_row.pfei ≈ evaluate(problem, [9.0, 27.0])[1].pfei
    @test parse_case_name(basename(case_dir)).range_nmi == 2000

    @test issubset(case_files, readdir(case_dir))
    @test isfile(joinpath(case_dir, "checkpoint", "best_marginal.jld2"))
    row = only(read_index(outputs_dir))
    @test row.status == "infeasible"
    @test occursin("max_span", row.reason)
    @test row.above_ceiling == true
    sweep = CSV.File(joinpath(case_dir, "offdesign.csv"))
    @test any(r.altitude_limited for r in sweep)
    @test all(r.max_altitude_m <= 9000.0 + 0.1 for r in sweep if r.converged)
    @test abspath(row.start_file) == abspath(start_file)
    expect_index_row(row, case_dir)
end

@testset "no converged design" begin
    # one weight iteration never converges
    case = case_toml() do c
        c["optimizer"]["design_iter"] = 1
        c["optimizer"]["maxeval"] = 3
    end
    outputs_dir = new_outputs_dir()
    case_dir = run_case(case; outputs_dir, figures = false)

    @test folders(outputs_dir) == [basename(case_dir)]
    @test issubset([input_files; "history.csv"], readdir(case_dir))
    @test isempty(intersect(readdir(case_dir), setdiff(case_files, ["history.csv"])))
    row = only(read_index(outputs_dir))
    @test row.case_name == basename(case_dir)
    @test row.status == "failed"
    @test text(row.reason) != ""
    @test all(blank(row[name]) for name in result_index_columns)
end

@testset "exception after the case folder exists" begin
    # a zero step makes the off-design sweep throw after the optimization
    case = case_toml(c -> c["offdesign"]["step_nmi"] = 0)
    outputs_dir = new_outputs_dir()
    @test_throws ArgumentError run_case(case; outputs_dir, figures = false)

    name = only(folders(outputs_dir))
    @test !isfile(joinpath(outputs_dir, name, "metadata.toml"))
    row = only(read_index(outputs_dir))
    @test row.case_name == name
    @test row.status == "failed"
    @test occursin("step", row.reason) && !occursin('\n', row.reason)
    @test all(blank(row[column]) for column in result_index_columns)
end

@testset "resume an interrupted case" begin
    # an earlier start time in the folder name, to tell it from the time of the resume
    name = "20250102T030405" * basename(complete_dir[])[16:end]
    case_dir = interrupted_case(complete_dir[], name)
    history_file = joinpath(case_dir, "history.csv")
    previous = countlines(history_file) - 2  # header and partial line
    checkpoint = read_checkpoint(joinpath(case_dir, "checkpoint", "best.jld2"))

    @test run_case(complete_case; resume = case_dir, figures = false) == case_dir

    rows = read_history(history_file)
    @test length(rows) > previous
    @test [r.eval for r in rows] == 1:length(rows)
    @test all(!ismissing(r.status) && !ismissing(r.eval_time_s) for r in rows)
    @test [rows[previous+1].wing_aspect_ratio, rows[previous+1].wing_sweep] ≈ checkpoint.x

    meta = TOML.parsefile(joinpath(case_dir, "metadata.toml"))
    @test meta["case_name"] == name
    @test DateTime(meta["start_time"]) == DateTime(2025, 1, 2, 3, 4, 5)
    @test meta["wall_time_s"] ≈ sum(r.eval_time_s for r in rows)
    @test meta["result"]["evaluations"] == length(rows)

    index = read_index(dirname(case_dir))
    @test length(index) == 2  # the row of the copied run and the resumed one
    expect_index_row(index[end], case_dir)

    @test_throws ErrorException run_case(complete_case; resume = case_dir, figures = false)
    @test length(read_index(dirname(case_dir))) == 2
end

@testset "resume is refused" begin
    name = basename(complete_dir[])
    # changed case => text the error must contain
    changed = [
        case_toml(limits = span_limit_toml(39.0)) => "constraints",
        case_toml(range_nmi = 2100) => "input",
        case_toml(c -> c["design_variables"] = variables_toml) => "design_variables",
    ]
    for (case, file) in changed
        case_dir = interrupted_case(complete_dir[], name)
        history = read(joinpath(case_dir, "history.csv"))
        err = thrown(() -> run_case(case; resume = case_dir, figures = false))
        @test err isa ErrorException && occursin(file, err.msg)
        @test read(joinpath(case_dir, "history.csv")) == history
        @test length(read_index(dirname(case_dir))) == 1
    end

    case_dir = interrupted_case(complete_dir[], name)
    rm(joinpath(case_dir, "checkpoint"); recursive = true)
    @test_throws ErrorException run_case(complete_case; resume = case_dir, figures = false)
    @test !isfile(joinpath(case_dir, "metadata.toml"))
end

@testset "shipped Jet-A $range_nmi nmi case" for range_nmi in (2700, 3000)
    case = TOML.parsefile(joinpath(fleet_dir, "cases", "jetA_$(range_nmi)nmi.toml"))
    @test sort(collect(keys(case))) == ["baseline", "constraints", "design_variables",
        "offdesign", "optimizer", "overrides"]
    @test case["optimizer"] == Dict("algorithm" => "LN_COBYLA", "maxeval" => 50000,
        "ftol_rel" => 1e-6, "design_iter" => 50, "checkpoint_every" => 250)
    @test case["offdesign"] == Dict("step_nmi" => 250, "ceiling" => 12496.8,
        "load_factor" => 0.8)
    @test case["overrides"] == Dict("Mission" => Dict("range" => ["$range_nmi.0 nmi"]))

    path(key) = joinpath(fleet_dir, case[key])
    input = joinpath(mktempdir(), "input.toml")
    merged = merge_overrides(TOML.parsefile(path("baseline")), case["overrides"])
    open(io -> TOML.print(io, merged), input, "w")
    ac = read_aircraft_model(input; templatefile = path("baseline"))
    problem = build_problem(ac, design_variables(path("design_variables"), ac),
        constraints(path("constraints")))
    @test [v.name for v in problem.design_variables] == active_names
    @test [c.name for c in problem.constraints] == [s["name"] for s in limit_specs]
end

@testset "LCH4 differs from Jet-A only in the fuel" begin
    toml(path...) = TOML.parsefile(joinpath(fleet_dir, path...))
    lch4_file = joinpath(config_dir, "baseline_LCH4.toml")
    baselines = [toml("config", "baseline_$fuel.toml") for fuel in ("LCH4", "jetA")]
    foreach(d -> foreach(k -> delete!(d, k), ("Fuel", "Aircraft Description")), baselines)
    @test baselines[1] == baselines[2]
    cases = [toml("cases", "$(fuel)_design_ranges.toml") for fuel in ("LCH4", "jetA")]
    foreach(c -> (delete!(c, "baseline"); delete!(c["overrides"]["Mission"], "range")), cases)
    @test cases[1] == cases[2]

    ac = read_aircraft_model(lch4_file; templatefile = lch4_file)
    @test endswith(case_name(ac, now(UTC)), "_LCH4_P190_R3000nmi_M080_bth-al-pu32-nohx")
    @test isempty(ac.engine.heat_exchangers)
    @test all(ac.pare[iehvapcombustor, :, 1] .== 492.6e3)
    size_aircraft!(ac; iter = 50, printiter = false)
    @test ac.fuse_tank.hvap ≈ 492.6e3 rtol = 1e-2
    @test ac.fuse_tank.placement == "both"
end

@testset "shipped cases have the required keys" begin
    for file in readdir(joinpath(fleet_dir, "cases"); join = true)
        case = TOML.parsefile(file)
        @test check_keys(case, CASE_KEYS, file; optional = ("start",)) === nothing
        @test check_keys(case["optimizer"], OPTIMIZER_KEYS, file) === nothing
        @test check_keys(case["offdesign"], OFFDESIGN_KEYS, file) === nothing
    end
end
