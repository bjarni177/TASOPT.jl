# Fixtures (sized_baseline, wing_problem, edited_toml, model_snapshot, ...) come from
# test_optimization.jl and test_optimize_design.jl
using CSV, Dates, SHA

name_time = DateTime(2026, 12, 20, 23, 35, 12)

@testset "case names" begin
    jet_name = "20261220T233512_JetA_P190_R3000nmi_M080_wing-nohx"
    @test case_name(baseline, name_time) == jet_name

    # LH2, rear tank, Al-2219 inner wall, polyurethane32, regenerative heat exchanger
    cryo = read_aircraft_model(joinpath(TASOPT.__TASOPTroot__, "../example/cryo_input.toml"))
    cryo_name = "20261220T233512_LH2_P189_R3000nmi_M080_aft-al-pu32-rg"
    @test case_name(cryo, name_time) == cryo_name

    for (name, fuel, pax, config) in ((jet_name, "JetA", 190, "wing-nohx"),
            (cryo_name, "LH2", 189, "aft-al-pu32-rg"))
        parsed = parse_case_name(name)
        @test keys(parsed) == (:start_time, :fuel, :pax, :range_nmi, :mach, :config)
        @test parsed.start_time == name_time
        @test parsed.fuel == fuel
        @test (parsed.pax, parsed.range_nmi) == (pax, 3000)
        @test parsed.mach ≈ 0.8
        @test parsed.config == config
    end

    # cryo aircraft with `edit!` applied
    edited(edit!, ac = cryo) = (model = deepcopy(ac); edit!(model); model)
    methane = edited(ac -> begin
        ac.options.opt_fuel = TASOPT.FuelType.CH4
        ac.fuse_tank.placement = "both"
        push!(ac.engine.heat_exchangers, deepcopy(ac.engine.heat_exchangers[1]))
        ac.engine.heat_exchangers[end].type = "InterC"  # listed after rg, named before it
    end)
    @test case_name(methane, name_time) ==
          "20261220T233512_LCH4_P189_R3000nmi_M080_bth-al-pu32-icrg"

    # model => text the error must contain ("" if the offending value has several spellings)
    inconsistent = [
        edited(ac -> ac.options.opt_fuel = TASOPT.FuelType.JetA) => "",  # fuselage tank
        edited(ac -> ac.options.has_wing_fuel = true) => "",             # cryogenic fuel in the wing
        edited(ac -> push!(ac.engine.heat_exchangers,
            deepcopy(cryo.engine.heat_exchangers[1])), baseline) => "",  # Jet-A with a heat exchanger
        edited(ac -> ac.fuse_tank.inner_material = TASOPT.StructuralAlloy("TASOPT-Al")) => "TASOPT-Al",
        edited(ac -> ac.fuse_tank.material_insul[2] = TASOPT.ThermalInsulator("mylar")) => "mylar",
        edited(ac -> ac.engine.heat_exchangers[1].type = "Radiator") => "Radiator",
        edited(ac -> ac.fuselage.cabin.exit_limit = 1000) => "1000",     # three digits
        edited(ac -> ac.parm[imRange, 1] = 10000 * 1852) => "10000",     # four digits
    ]
    for (model, value) in inconsistent
        err = try case_name(model, name_time) catch e; e end
        @test err isa ErrorException && occursin(value, err.msg)
    end

    malformed = ["", "$(jet_name)_extra", "x$jet_name", "$jet_name.toml",
        replace(jet_name, "T233512" => "T2335"), replace(jet_name, "20261220" => "20261320"),
        replace(jet_name, "JetA" => "Diesel"), replace(jet_name, "P190" => "P80"),
        replace(jet_name, "R3000nmi" => "R3000"), replace(jet_name, "M080" => "M80"),
        replace(jet_name, "nohx" => "xx"), replace(jet_name, "wing" => "tail"),
        replace(jet_name, "_wing-nohx" => "")]
    for name in malformed
        @test_throws ErrorException parse_case_name(name)
    end
end

git(args...) = readchomp(Cmd(["git", "-C", @__DIR__, args...]))

baseline_toml = joinpath(config_dir, "baseline_jetA.toml")
save_settings = Dict{String, Any}("algorithm" => "LN_NELDERMEAD", "maxeval" => 10,
    "ftol_rel" => 1e-6)
case_files = sort(["aircraft.jld2", "history.csv", "offdesign.csv", "sizing.txt",
    "sizing.csv", "metadata.toml"])  # the tests write no figures

# Span limit under the baseline span and a fan diameter limit, in the given file order
function two_limit_toml(span_limit, fan_limit; reversed = false)
    return edited_toml(limits_toml) do s
        filter!(d -> d["name"] in ("max_span", "max_fan_diameter"), s)
        entry(s, "max_span")["limit"] = span_limit
        entry(s, "max_fan_diameter")["limit"] = fan_limit
        reversed && reverse!(s)
    end
end

# Optimize in a new case folder and return what save_case needs
function optimized_case(limits; maxeval)
    problem = build_problem(baseline, wing_problem.design_variables, constraints(limits))
    case_dir = mktempdir()
    result = run_in_case(case_dir, problem, maxeval)
    return case_dir, problem, result, offdesign_sweep(result.model; step_nmi = 1000)
end
run_in_case(case_dir, problem, maxeval) = optimize_design(problem; maxeval, algorithm = :LN_NELDERMEAD,
    history_file = joinpath(case_dir, "history.csv"), checkpoint_dir = mktempdir())

# Metadata entries that follow from the problem, the best design and the limits file
function expect_metadata(meta, problem, result, limits)
    ac = result.model
    @test meta["case_name"] == case_name(ac, name_time)
    @test DateTime(meta["start_time"]) == name_time
    @test meta["wall_time_s"] == 12.5
    @test meta["baseline_toml"] == baseline_toml
    @test meta["baseline_sha256"] == bytes2hex(sha256(read(baseline_toml)))
    @test meta["design_range_nmi"] ≈ 3000
    @test meta["design_mach"] ≈ 0.8
    @test meta["payload_pax"] ≈ 190
    @test meta["payload_N"] == ac.parm[imWpay, 1]
    @test meta["exit_limit"] == 190
    @test meta["load_factor"] ≈ 1.0
    burned_N = ac.parm[imPFEI, 1] * TASOPT.gee / ac.parg[igLHVfuel] *
        ac.parm[imWpay, 1] * ac.parm[imRange, 1]
    @test meta["reserve_fraction"] ≈ ac.parm[imWfres, 1] / burned_N rtol = 1e-7  # weight loop tolerance

    @test meta["result"]["feasible"] == result.best.feasible
    @test meta["result"]["pfei"] == result.best.pfei
    @test meta["result"]["return_code"] == String(result.return_code)
    @test meta["result"]["evaluations"] == result.evaluations
    @test meta["result"]["restarts"] == result.restarts
    @test meta["result"]["failed_evaluations"] == count(e -> e.status != :ok, result.history)
    @test meta["optimizer"] == merge(save_settings, Dict("design_iter" => 50))

    variables = meta["design_variable"]
    @test [v["name"] for v in variables] == [v.name for v in problem.design_variables]
    @test [v["value"] for v in variables] == result.best.x
    for (saved, v) in zip(variables, problem.design_variables)
        @test (saved["lower"], saved["upper"], saved["initial_step"]) ==
              (v.lower, v.upper, v.initial_step)
    end

    specs = TOML.parsefile(limits)["constraint"]
    saved_limits = meta["constraint"]
    @test [c["name"] for c in saved_limits] == [c.name for c in problem.constraints]
    for (saved, c, g) in zip(saved_limits, problem.constraints, result.best.constraint_values)
        spec = entry(specs, c.name)
        @test (saved["kind"], saved["limit"], saved["unit"]) ==
              (spec["kind"], spec["limit"], spec["unit"])
        @test saved["violation"] == g
        @test saved["tolerance"] == c.tolerance
        @test saved["active"] == (g >= -0.01)
    end
end

function expect_sizing_table(path, ac)
    table = CSV.File(path)
    @test propertynames(table) == [:quantity, :value, :unit]

    mapping = CSV.File(joinpath(@__DIR__, "..", "reference", "tasopt_mapping.csv"))
    takeoff = "takeoff field length (MTOW; ISA; SL)"
    expected = String[]
    units = Dict{String, String}()
    for row in mapping
        row.status in ("direct", "derived", "input") || row.quantity == takeoff || continue
        names = row.quantity == "MLW" ? ["landing weight, design mission"] :
            startswith(row.quantity, "HPC/LPC") ? ["HPC pressure ratio", "LPC pressure ratio"] :
            [row.quantity]
        append!(expected, names)
        ismissing(row.unit_SI) || foreach(n -> units[n] = row.unit_SI, names)
    end
    # not in the mapping
    append!(expected, ["fuel, design mission", "L/D, start of cruise", "TSFC, start of cruise"])
    @test [r.quantity for r in table] == expected

    saved = Dict(r.quantity => r for r in table)
    merge!(units, Dict("fan diameter" => "m", "nacelle length" => "m",
        "vertical tail height" => "m", "horizontal tail area" => "m2",
        "vertical tail area" => "m2", "engine dry weight" => "kg"))
    for (name, unit) in units
        @test haskey(saved, name) && saved[name].unit == unit
    end

    gee = TASOPT.gee
    values = [
        "max seats (all-economy)" => 190,
        "MTOW" => ac.parg[igWMTO] / gee,
        "landing weight, design mission" => ac.para[iafracW, ipdescentn, 1] * ac.parg[igWMTO] / gee,
        "max fuel capacity (volume)" => 0.9 * ac.parg[igWfmax] / (ac.parg[igrhofuel] * gee),
        "wingspan (no winglets)" => ac.wing.layout.span,
        "rated takeoff thrust" => ac.pare[ieFe, ipstatic, 1] / 1000,
        "HPC pressure ratio" => ac.pare[iepihc, ipstatic, 1],
        "LPC pressure ratio" => ac.pare[iepilc, ipstatic, 1],
        "overall pressure ratio" => ac.pare[iepilc, ipstatic, 1] * ac.pare[iepihc, ipstatic, 1],
        "engine dry weight" => ac.parg[igWebare] / ac.parg[igneng] / gee,
        takeoff => ac.parm[imlBF, 1],
        "fuel, design mission" => ac.parm[imWfuel, 1] / gee,
        "L/D, start of cruise" => ac.para[iaCL, ipcruise1, 1] / ac.para[iaCD, ipcruise1, 1],
        # fuel flow of one engine per thrust, kg/(N s) -> g/(kN s)
        "TSFC, start of cruise" => ac.pare[iemfuel, ipcruise1, 1] /
            (ac.pare[ieFe, ipcruise1, 1] * ac.parg[igneng]) * 1e6,
    ]
    for (name, value) in values
        @test haskey(saved, name) && saved[name].value ≈ value
    end
end

@testset "saving a finished case" begin
    span_limit = sized_baseline.wing.layout.span - 0.3
    limits = two_limit_toml(span_limit, 2.0)
    case_dir, problem, result, offdesign_rows = optimized_case(limits; maxeval = 10)
    @test result.best.feasible

    # the limits are looked up by name, so the file order does not matter
    reversed_limits = two_limit_toml(span_limit, 2.0; reversed = true)
    before = model_snapshot(result.model)
    save_case(case_dir, problem, result, offdesign_rows; baseline_toml,
        constraints_toml = reversed_limits, start_time = name_time, wall_time_s = 12.5,
        settings = save_settings, figures = false)
    @test changed_paths(before, model_snapshot(result.model)) == String[]

    @test sort(readdir(case_dir)) == case_files  # no temporary file left
    @test all(filesize(joinpath(case_dir, file)) > 0 for file in readdir(case_dir))

    reloaded = quickload_aircraft(joinpath(case_dir, "aircraft.jld2"))
    size_aircraft!(reloaded; iter = 50, printiter = false)
    @test reloaded.parm[imPFEI, 1] ≈ result.best.pfei rtol = 1e-6

    table = CSV.File(joinpath(case_dir, "offdesign.csv"))
    @test propertynames(table) == collect(keys(offdesign_rows[1]))
    @test [r.range_nmi for r in table] ≈ [r.range_nmi for r in offdesign_rows]

    text = read(joinpath(case_dir, "sizing.txt"), String)
    @test !occursin('\e', text)
    for output in (TASOPT.weight_buildup, TASOPT.geometry, TASOPT.aero)
        @test occursin(sprint(io -> output(result.model; io)), text)
    end

    expect_sizing_table(joinpath(case_dir, "sizing.csv"), result.model)

    meta = TOML.parsefile(joinpath(case_dir, "metadata.toml"))
    expect_metadata(meta, problem, result, limits)
    @test meta["start_file"] == ""
    @test meta["git_commit"] == git("rev-parse", "HEAD")
    @test meta["git_dirty"] == !isempty(git("status", "--porcelain", "--untracked-files=no"))
    @test !entry(meta["constraint"], "max_fan_diameter")["active"]
end

@testset "saving an infeasible case without git" begin
    # one evaluation: the best design is the baseline, 0.5 % inside the fan diameter limit
    limits = two_limit_toml(5.0, sized_baseline.parg[igdfan] / 0.995)
    case_dir, problem, result, offdesign_rows = optimized_case(limits; maxeval = 1)
    @test !result.best.feasible
    result = OptimizationResult(result.return_code, result.best, result.model,
        result.history, result.evaluations, 3)  # a restarted run

    withenv("PATH" => mktempdir()) do
        save_case(case_dir, problem, result, offdesign_rows; baseline_toml,
            constraints_toml = limits, start_time = name_time, wall_time_s = 12.5,
            settings = save_settings, start_file = "warm.jld2", figures = false)
    end
    @test sort(readdir(case_dir)) == case_files

    meta = TOML.parsefile(joinpath(case_dir, "metadata.toml"))
    expect_metadata(meta, problem, result, limits)
    @test meta["start_file"] == "warm.jld2"
    @test meta["git_commit"] == "unknown"
    @test meta["git_dirty"]
    @test all(c["active"] for c in meta["constraint"])

    # nothing to save without a converged design: fails before writing any file
    empty_dir = mktempdir()
    nothing_found = OptimizationResult(:FAILURE, nothing, nothing, Evaluation[], 0, 0)
    @test_throws ErrorException save_case(empty_dir, problem, nothing_found, offdesign_rows;
        baseline_toml, constraints_toml = limits, start_time = name_time, wall_time_s = 12.5,
        settings = save_settings)
    @test isempty(readdir(empty_dir))
end
