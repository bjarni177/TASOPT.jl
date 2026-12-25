config_dir = joinpath(@__DIR__, "..", "config")
variables_toml = joinpath(config_dir, "design_variables_narrowbody.toml")
limits_toml = joinpath(config_dir, "constraints_narrowbody.toml")
variable_specs = TOML.parsefile(variables_toml)["variable"]
limit_specs = TOML.parsefile(limits_toml)["constraint"]
active_names = [s["name"] for s in variable_specs if s["active"]]

baseline = read_aircraft_model(joinpath(config_dir, "baseline_jetA.toml"))
sized_baseline = deepcopy(baseline)
size_aircraft!(sized_baseline; iter = 50, printiter = false)

# Copy of a config file with `edit!` applied to its list of entries
function edited_toml(edit!, path)
    data = TOML.parsefile(path)
    edit!(only(values(data)))
    copy_path = joinpath(mktempdir(), basename(path))
    open(io -> TOML.print(io, data), copy_path, "w")
    return copy_path
end
entry(entries, name) = only(filter(s -> s["name"] == name, entries))

# All numbers stored in the par arrays and component structs, keyed by field path
function model_snapshot(ac)
    values_by_path = Dict{String, Any}()
    function collect!(obj, path)
        if obj isa Union{Number, AbstractString, AbstractArray{<:Number}}
            values_by_path[path] = deepcopy(obj)
        elseif isstructtype(typeof(obj)) && !(obj isa Union{AbstractArray, Function, Type, Module})
            for field in fieldnames(typeof(obj))
                field == :airsection && continue
                isdefined(obj, field) && collect!(getfield(obj, field), "$path.$field")
            end
        end
    end
    for field in (:parg, :parm, :para, :pare, :is_sized, :wing, :htail, :vtail, :fuselage)
        collect!(getfield(ac, field), String(field))
    end
    return values_by_path
end
changed_paths(a, b) = sort([k for k in union(keys(a), keys(b)) if !isequal(get(a, k, nothing), get(b, k, nothing))])

# name => (value read from the aircraft, documented write of mission 1)
documented_variables = Dict(
    "wing_aspect_ratio" => (ac -> ac.wing.layout.AR, (ac, v) -> ac.wing.layout.AR = v),
    "wing_sweep" => (ac -> ac.wing.layout.sweep, (ac, v) -> ac.wing.layout.sweep = v),
    "wing_inboard_taper" => (ac -> ac.wing.inboard.λ, (ac, v) -> ac.wing.inboard.λ = v),
    "wing_outboard_taper" => (ac -> ac.wing.outboard.λ, (ac, v) -> ac.wing.outboard.λ = v),
    "wing_root_thickness_to_chord" => (ac -> ac.wing.inboard.cross_section.thickness_to_chord,
        (ac, v) -> ac.wing.inboard.cross_section.thickness_to_chord = v),
    "wing_break_thickness_to_chord" => (ac -> ac.wing.outboard.cross_section.thickness_to_chord,
        (ac, v) -> ac.wing.outboard.cross_section.thickness_to_chord = v),
    "cruise_cl" => (ac -> ac.para[iaCL, ipcruise1, 1],
        (ac, v) -> ac.para[iaCL, ipclimb1+1:ipdescentn-1, 1] .= v),
    "cruise_altitude" => (ac -> ac.para[iaalt, ipcruise1, 1],
        (ac, v) -> ac.para[iaalt, ipclimbn:ipcruise1, 1] .= v),
    "wing_rcls" => (ac -> ac.para[iarcls, ipcruise1, 1],
        (ac, v) -> ac.para[iarcls, ipclimb2:ipdescent4, 1] .= v),
    "wing_rclt" => (ac -> ac.para[iarclt, ipcruise1, 1],
        (ac, v) -> ac.para[iarclt, ipclimb2:ipdescent4, 1] .= v),
    "cruise_tt4" => (ac -> ac.pare[ieTt4, ipcruise1, 1],
        (ac, v) -> ac.pare[ieTt4, ipcruise1:ipcruise2, 1] .= v),
    "fan_pr" => (ac -> ac.pare[iepif, ipcruise1, 1], (ac, v) -> ac.pare[iepif, ipcruise1, 1] = v),
    "hpc_pr" => (ac -> ac.pare[iepihc, ipcruise1, 1], (ac, v) -> ac.pare[iepihc, ipcruise1, 1] = v),
    "bpr" => (ac -> ac.pare[ieBPR, ipcruise1, 1], (ac, v) -> ac.pare[ieBPR, ipcruise1, 1] = v),
    "lpc_pr" => (ac -> ac.pare[iepilc, ipcruise1, 1], (ac, v) -> ac.pare[iepilc, ipcruise1, 1] = v),
    "wing_break_position" => (ac -> ac.wing.layout.ηs, (ac, v) -> ac.wing.layout.ηs = v),
    "wing_box_width_to_chord" => (ac -> ac.wing.inboard.cross_section.width_to_chord,
        (ac, v) -> (ac.wing.inboard.cross_section.width_to_chord = v;
                    ac.wing.outboard.cross_section.width_to_chord = v)),
    "top_of_climb_throttle" => (ac -> ac.parg[igfTt4CLn], (ac, v) -> ac.parg[igfTt4CLn] = v),
    "bottom_of_climb_throttle" => (ac -> ac.parg[igfTt4CL1], (ac, v) -> ac.parg[igfTt4CL1] = v),
    "htail_aspect_ratio" => (ac -> ac.htail.layout.AR, (ac, v) -> ac.htail.layout.AR = v),
    "htail_sweep" => (ac -> ac.htail.layout.sweep, (ac, v) -> ac.htail.layout.sweep = v),
    "vtail_sweep" => (ac -> ac.vtail.layout.sweep, (ac, v) -> ac.vtail.layout.sweep = v),
    "takeoff_tt4" => (ac -> ac.pare[ieTt4, iptakeoff, 1],
        (ac, v) -> ac.pare[ieTt4, ipstatic:iptakeoff, 1] .= v),
    "engine_spanwise_position" => (ac -> ac.wing.η_engine, (ac, v) -> ac.wing.η_engine = v),
)

@testset "design variables from file" begin
    dvars = design_variables(variables_toml, baseline)
    @test length(dvars) == 20
    @test [v.name for v in dvars] == active_names
    for v in dvars
        spec = entry(variable_specs, v.name)
        @test (v.lower, v.upper, v.initial_step) == (spec["lower"], spec["upper"], spec["initial_step"])
        @test v.initial == documented_variables[v.name][1](baseline)
    end

    switched_on = edited_toml(s -> entry(s, "takeoff_tt4")["active"] = true, variables_toml)
    @test [v.name for v in design_variables(switched_on, baseline)] ==
          [s["name"] for s in variable_specs if s["active"] || s["name"] == "takeoff_tt4"]

    for name in ("wing_aspect_ratio", "takeoff_tt4")  # active and inactive
        renamed = edited_toml(s -> entry(s, name)["name"] = "unknown_variable", variables_toml)
        err = try design_variables(renamed, baseline) catch e; e end
        @test err isa ErrorException && occursin("unknown_variable", err.msg)
    end

    narrowed = edited_toml(s -> entry(s, "wing_aspect_ratio")["lower"] = 11.0, variables_toml)
    clamped = @test_logs (:warn, r"wing_aspect_ratio") match_mode = :any design_variables(narrowed, baseline)
    @test clamped[1].initial == 11.0

    undocumented = edited_toml(s -> foreach(d -> delete!(d, "target"), s), variables_toml)
    fields(v) = (v.name, v.lower, v.upper, v.initial, v.initial_step)
    @test fields.(design_variables(undocumented, baseline)) == fields.(dvars)
end

@testset "setters and getters" begin
    all_active = edited_toml(s -> foreach(d -> d["active"] = true, s), variables_toml)
    dvars = design_variables(all_active, baseline)
    @test length(dvars) == length(documented_variables) == 24

    two_missions = deepcopy(baseline)
    two_missions.parm = repeat(baseline.parm, 1, 2)
    two_missions.para = repeat(baseline.para, 1, 1, 2)
    two_missions.pare = repeat(baseline.pare, 1, 1, 2)

    for v in dvars
        @testset "$(v.name)" begin
            value = v.lower + 0.3 * (v.upper - v.lower)
            actual, expected = deepcopy(two_missions), deepcopy(two_missions)
            v.setter!(actual, value)
            documented_variables[v.name][2](expected, value)
            @test !isempty(changed_paths(model_snapshot(two_missions), model_snapshot(expected)))
            @test changed_paths(model_snapshot(actual), model_snapshot(expected)) == String[]
            @test v.getter(actual) == value
        end
    end
end

@testset "constraints" begin
    cons = constraints(limits_toml)
    @test length(cons) == 11
    @test [c.name for c in cons] == [s["name"] for s in limit_specs]
    @test [c.tolerance for c in cons] == [s["tolerance"] for s in limit_specs]
    weights = Dict("max_span" => 25, "max_fuel_volume" => 10, "max_Tt3" => 5)
    @test [c.penalty_weight for c in cons] == [get(weights, c.name, 1) for c in cons]

    ac = sized_baseline
    air_temperature(name) = entry(limit_specs, name)["air_temperature"]
    quantities = Dict(
        "max_span" => ac.wing.layout.span,
        "max_cruise_altitude" => maximum(ac.para[iaalt, :, 1]),
        "min_top_of_climb_rate" => ac.para[iagamV, ipclimbn, 1] * ac.pare[ieu0, ipclimbn, 1],
        "max_Tt3" => maximum(ac.pare[ieTt3, :, 1]),
        "max_fan_diameter" => ac.parg[igdfan],
        "max_hot_day_field_length" =>
            hot_day_takeoff(ac, air_temperature("max_hot_day_field_length")).field_length,
        "min_second_segment_climb" =>
            hot_day_takeoff(ac, air_temperature("min_second_segment_climb")).climb_gradient,
        "max_fuel_volume" => ac.parg[igWfuel] / (0.9 * ac.parg[igWfmax]),
        "fan_PR_le_LPC_PR" => ac.pare[iepif, ipcruise1, 1] / ac.pare[iepilc, ipcruise1, 1],
        "engine_inboard_of_break" => ac.wing.η_engine / ac.wing.layout.ηs,
        "engine_fuselage_clearance" => ac.wing.η_engine * ac.wing.layout.span / 2 /
            (ac.fuselage.layout.cross_section.radius + 0.5 * 1.3 * ac.parg[igdfan] + 1.0),
    )
    g = [c.func(ac) for c in cons]
    for (value, spec) in zip(g, limit_specs)
        ratio = quantities[spec["name"]] / spec["limit"]
        @test value ≈ (spec["kind"] == "max" ? ratio - 1 : 1 - ratio)
    end
    # the unoptimized baseline violates these
    @test [c.name for (c, value) in zip(cons, g) if value > 0] ==
          ["max_span", "max_hot_day_field_length", "min_second_segment_climb", "max_fuel_volume"]

    # highest altitude of any point of the design mission
    altitude = only(filter(c -> c.name == "max_cruise_altitude", cons))
    @test entry(limit_specs, "max_cruise_altitude")["limit"] == 12496.8
    @test altitude.tolerance == 1e-4
    @test altitude.func(ac) <= 0
    too_high = deepcopy(ac)
    too_high.para[iaalt, ipcruisen, 1] = 13000.0
    @test altitude.func(too_high) ≈ 13000.0 / 12496.8 - 1

    undocumented = edited_toml(s -> foreach(d -> delete!(d, "quantity"), s), limits_toml)
    @test [(c.name, c.tolerance, c.func(ac)) for c in constraints(undocumented)] ==
          [(c.name, c.tolerance, value) for (c, value) in zip(cons, g)]

    renamed = edited_toml(s -> s[1]["name"] = "unknown_constraint", limits_toml)
    err = try constraints(renamed) catch e; e end
    @test err isa ErrorException && occursin("unknown_constraint", err.msg)

    for name in ("max_hot_day_field_length", "min_second_segment_climb")
        incomplete = edited_toml(s -> delete!(entry(s, name), "air_temperature"), limits_toml)
        err = try constraints(incomplete) catch e; e end
        @test err isa ErrorException && occursin(name, err.msg)
    end
end

baseline_problem = build_problem(baseline, design_variables(variables_toml, baseline), constraints(limits_toml))
baseline_x = [v.initial for v in baseline_problem.design_variables]

@testset "design vector scaling" begin
    lower = [v.lower for v in baseline_problem.design_variables]
    upper = [v.upper for v in baseline_problem.design_variables]
    @test encode_design_vector(baseline_problem, lower) ≈ zeros(20)
    @test encode_design_vector(baseline_problem, upper) ≈ ones(20)
    @test decode_design_vector(baseline_problem, fill(0.25, 22)) ≈ lower .+ 0.25 .* (upper .- lower)
    @test decode_design_vector(baseline_problem, encode_design_vector(baseline_problem, baseline_x)) ≈ baseline_x
end

function expect_no_result(evaluation, model, status)
    @test evaluation.status == status
    @test isnan(evaluation.pfei)
    @test length(evaluation.constraint_values) == 11 && all(isnan, evaluation.constraint_values)
    @test !evaluation.feasible
    @test model === nothing
end

@testset "evaluation" begin
    before = model_snapshot(baseline)
    @test baseline_problem.design_iter == 50

    evaluation, model = evaluate(baseline_problem, baseline_x)
    @test evaluation.status == :ok
    @test evaluation.x == baseline_x
    @test evaluation.pfei ≈ sized_baseline.parm[imPFEI, 1] rtol = 1e-8
    @test evaluation.pfei == model.parm[imPFEI, 1]
    @test evaluation.constraint_values == [c.func(model) for c in baseline_problem.constraints]
    @test !evaluation.feasible  # fuel volume and field length
    # inactive variables keep the baseline value
    @test model.pare[ieTt4, ipstatic:ipcruise2, 1] == sized_baseline.pare[ieTt4, ipstatic:ipcruise2, 1]
    @test changed_paths(before, model_snapshot(baseline)) == String[]

    short_problem = build_problem(baseline, baseline_problem.design_variables,
        baseline_problem.constraints; design_iter = 3)
    evaluation, model = evaluate(short_problem, baseline_x)
    expect_no_result(evaluation, model, :failed)
    @test !isempty(evaluation.message)

    throwing_x = copy(baseline_x)
    throwing_x[findfirst(==("bpr"), active_names)] = 15.0
    evaluation, model = evaluate(baseline_problem, throwing_x)
    expect_no_result(evaluation, model, :failed)
    @test occursin("ErrorException", evaluation.message)
    @test changed_paths(before, model_snapshot(baseline)) == String[]

    problem_with_setter(setter!) = build_problem(baseline,
        [OptimizationDesignVariable("faulty", 0.0, 1.0, 0.5, 0.01, ac -> 0.5, setter!)],
        baseline_problem.constraints)

    broken = problem_with_setter((ac, value) -> sin("not a number"))
    evaluation, model = @test_logs (:warn, r"MethodError") match_mode = :any evaluate(broken, [0.5])
    expect_no_result(evaluation, model, :error)
    @test occursin("MethodError", evaluation.message)

    interrupted = problem_with_setter((ac, value) -> throw(InterruptException()))
    @test_throws InterruptException evaluate(interrupted, [0.5])
end
