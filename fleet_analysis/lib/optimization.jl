using TASOPT, NLopt, TOML, CSV, Plots

isdefined(Main, :igAR) || include(TASOPT.__TASOPTindices__)
include("case_io.jl")

struct OptimizationDesignVariable
    name::String
    lower::Float64          # bounds, initial value and initial step in physical units
    upper::Float64
    initial::Float64
    initial_step::Float64
    getter::Function        # ac -> value
    setter!::Function       # (ac, value) -> write the value into ac
end

struct OptimizationConstraint
    name::String
    func::Function          # ac -> normalized g, satisfied if g <= 0
    tolerance::Float64
    penalty_weight::Float64
end

struct AircraftOptimizationProblem
    base_model::TASOPT.aircraft
    design_variables::Vector{OptimizationDesignVariable}
    constraints::Vector{OptimizationConstraint}
    design_iter::Int        # weight-loop iterations per sizing
end

struct Evaluation
    x::Vector{Float64}      # physical units
    pfei::Float64
    constraint_values::Vector{Float64}
    feasible::Bool
    status::Symbol          # :ok, :failed (sizing) or :error (unexpected exception)
    message::String
end

# TOML variable name => (getter, setter!), mission 1
const DESIGN_VARIABLE_ACCESSORS = Dict(
    "wing_aspect_ratio" => (
        ac -> ac.wing.layout.AR,
        (ac, v) -> ac.wing.layout.AR = v),
    "wing_sweep" => (
        ac -> ac.wing.layout.sweep,
        (ac, v) -> ac.wing.layout.sweep = v),
    "wing_inboard_taper" => (
        ac -> ac.wing.inboard.λ,
        (ac, v) -> ac.wing.inboard.λ = v),
    "wing_outboard_taper" => (
        ac -> ac.wing.outboard.λ,
        (ac, v) -> ac.wing.outboard.λ = v),
    "wing_root_thickness_to_chord" => (
        ac -> ac.wing.inboard.cross_section.thickness_to_chord,
        (ac, v) -> ac.wing.inboard.cross_section.thickness_to_chord = v),
    "wing_break_thickness_to_chord" => (
        ac -> ac.wing.outboard.cross_section.thickness_to_chord,
        (ac, v) -> ac.wing.outboard.cross_section.thickness_to_chord = v),
    "cruise_cl" => (
        ac -> ac.para[iaCL, ipcruise1, 1],
        (ac, v) -> ac.para[iaCL, ipclimb1+1:ipdescentn-1, 1] .= v),
    "cruise_altitude" => (
        ac -> ac.para[iaalt, ipcruise1, 1],
        (ac, v) -> ac.para[iaalt, ipclimbn:ipcruise1, 1] .= v),
    "wing_rcls" => (
        ac -> ac.para[iarcls, ipcruise1, 1],
        (ac, v) -> ac.para[iarcls, ipclimb2:ipdescent4, 1] .= v),
    "wing_rclt" => (
        ac -> ac.para[iarclt, ipcruise1, 1],
        (ac, v) -> ac.para[iarclt, ipclimb2:ipdescent4, 1] .= v),
    "cruise_tt4" => (
        ac -> ac.pare[ieTt4, ipcruise1, 1],
        (ac, v) -> ac.pare[ieTt4, ipcruise1:ipcruise2, 1] .= v),
    "fan_pr" => (
        ac -> ac.pare[iepif, ipcruise1, 1],
        (ac, v) -> ac.pare[iepif, ipcruise1, 1] = v),
    "hpc_pr" => (
        ac -> ac.pare[iepihc, ipcruise1, 1],
        (ac, v) -> ac.pare[iepihc, ipcruise1, 1] = v),
    "bpr" => (
        ac -> ac.pare[ieBPR, ipcruise1, 1],
        (ac, v) -> ac.pare[ieBPR, ipcruise1, 1] = v),
    "lpc_pr" => (
        ac -> ac.pare[iepilc, ipcruise1, 1],
        (ac, v) -> ac.pare[iepilc, ipcruise1, 1] = v),
    "wing_break_position" => (
        ac -> ac.wing.layout.ηs,
        (ac, v) -> ac.wing.layout.ηs = v),
    "wing_box_width_to_chord" => (
        ac -> ac.wing.inboard.cross_section.width_to_chord,
        (ac, v) -> begin
            ac.wing.inboard.cross_section.width_to_chord = v
            ac.wing.outboard.cross_section.width_to_chord = v
        end),
    "top_of_climb_throttle" => (
        ac -> ac.parg[igfTt4CLn],
        (ac, v) -> ac.parg[igfTt4CLn] = v),
    "bottom_of_climb_throttle" => (
        ac -> ac.parg[igfTt4CL1],
        (ac, v) -> ac.parg[igfTt4CL1] = v),
    "htail_aspect_ratio" => (
        ac -> ac.htail.layout.AR,
        (ac, v) -> ac.htail.layout.AR = v),
    "htail_sweep" => (
        ac -> ac.htail.layout.sweep,
        (ac, v) -> ac.htail.layout.sweep = v),
    "vtail_sweep" => (
        ac -> ac.vtail.layout.sweep,
        (ac, v) -> ac.vtail.layout.sweep = v),
    "takeoff_tt4" => (
        ac -> ac.pare[ieTt4, iptakeoff, 1],
        (ac, v) -> ac.pare[ieTt4, ipstatic:iptakeoff, 1] .= v),
    "engine_spanwise_position" => (
        ac -> ac.wing.η_engine,
        (ac, v) -> ac.wing.η_engine = v),
)

# Weight of the fuel that fits the tanks [N]. Only a part of the wing-tank volume is usable; a
# cryogenic tank is sized for its fuel.
usable_fuel_capacity(ac) =
    ac.parg[igWfmax] * (ac.options.has_wing_fuel ? ac.parg[igrWfmax] : 1.0)

# TOML constraint name => (quantity compared with the limit, penalty weight)
const CONSTRAINT_QUANTITIES = Dict(
    "max_span" => (
        ac -> ac.wing.layout.span, 25.0),
    "min_top_of_climb_rate" => (
        ac -> ac.para[iagamV, ipclimbn, 1] * ac.pare[ieu0, ipclimbn, 1], 1.0),
    "max_Tt3" => (
        ac -> maximum(ac.pare[ieTt3, :, 1]), 5.0),
    "max_fan_diameter" => (
        ac -> ac.parg[igdfan], 1.0),
    "max_balanced_field_length" => (
        ac -> ac.parm[imlBF, 1], 1.0),
    "max_cruise_altitude" => (
        ac -> maximum(ac.para[iaalt, :, 1]), 1.0),
    "max_fuel_volume" => (
        ac -> ac.parg[igWfuel] / usable_fuel_capacity(ac), 10.0),
    "fan_PR_le_LPC_PR" => (
        ac -> ac.pare[iepif, ipcruise1, 1] / ac.pare[iepilc, ipcruise1, 1], 1.0),
    "engine_inboard_of_break" => (
        ac -> ac.wing.η_engine / ac.wing.layout.ηs, 1.0),
    # engine position over fuselage radius + half nacelle width (1.3 fan diameters) + 1 m gap
    "engine_fuselage_clearance" => (
        ac -> ac.wing.η_engine * ac.wing.layout.span / 2 /
            (ac.fuselage.layout.cross_section.radius + 0.5 * 1.3 * ac.parg[igdfan] + 1.0), 1.0),
)

"""
    design_variables(spec_toml, ac)

Active design variables of `spec_toml`, in file order. Initial values are read from `ac`
and clamped to the bounds.
"""
function design_variables(spec_toml, ac)
    variables = OptimizationDesignVariable[]
    for spec in TOML.parsefile(spec_toml)["variable"]
        name = spec["name"]
        haskey(DESIGN_VARIABLE_ACCESSORS, name) || error("Unknown design variable \"$name\"")
        spec["active"] || continue
        getter, setter! = DESIGN_VARIABLE_ACCESSORS[name]
        lower, upper = spec["lower"], spec["upper"]
        value = getter(ac)
        initial = clamp(value, lower, upper)
        initial == value ||
            @warn "Initial $name = $value is outside [$lower, $upper]; using $initial"
        push!(variables, OptimizationDesignVariable(
            name, lower, upper, initial, spec["initial_step"], getter, setter!))
    end
    return variables
end

"""
    constraints(limits_toml)

Constraints of `limits_toml`, in file order, as normalized violations `g <= 0`.
"""
function constraints(limits_toml)
    return map(TOML.parsefile(limits_toml)["constraint"]) do spec
        name, kind, limit = spec["name"], spec["kind"], spec["limit"]
        haskey(CONSTRAINT_QUANTITIES, name) || error("Unknown constraint \"$name\"")
        kind in ("max", "min") || error("Constraint \"$name\": kind must be \"max\" or \"min\"")
        quantity, penalty_weight = CONSTRAINT_QUANTITIES[name]
        func = kind == "max" ? ac -> quantity(ac) / limit - 1 : ac -> 1 - quantity(ac) / limit
        OptimizationConstraint(name, func, spec["tolerance"], penalty_weight)
    end
end

"""
    build_problem(ac, dvars, cons; design_iter = 50)

Optimization problem for the design mission of `ac`.
"""
function build_problem(ac, dvars, cons; design_iter = 50)
    return AircraftOptimizationProblem(ac, dvars, cons, design_iter)
end

"""
    encode_design_vector(problem, x)

Scale physical design values to [0, 1] between the bounds.
"""
function encode_design_vector(problem, x)
    return [(value - v.lower) / (v.upper - v.lower)
            for (v, value) in zip(problem.design_variables, x)]
end

"""
    decode_design_vector(problem, x_scaled)

Physical design values from values scaled to [0, 1].
"""
function decode_design_vector(problem, x_scaled)
    return [v.lower + value * (v.upper - v.lower)
            for (v, value) in zip(problem.design_variables, x_scaled)]
end

"""
    evaluate(problem, x_physical) -> (evaluation, model)

Size a copy of the base aircraft with design values `x_physical`. `model` is the sized
aircraft, or `nothing` if the status is not `:ok`.
"""
function evaluate(problem, x_physical)
    x = collect(Float64, x_physical)
    failure(status, message) = (Evaluation(x, NaN, fill(NaN, length(problem.constraints)),
        false, status, message), nothing)
    try
        ac = deepcopy(problem.base_model)
        for (v, value) in zip(problem.design_variables, x)
            v.setter!(ac, value)
        end
        size_aircraft!(ac; iter = problem.design_iter, printiter = false) ||
            return failure(:failed, "sizing did not converge")

        pfei = ac.parm[imPFEI, 1]
        isfinite(pfei) || return failure(:failed, "PFEI is not finite")
        values = Float64[c.func(ac) for c in problem.constraints]
        bad = findfirst(!isfinite, values)
        isnothing(bad) ||
            return failure(:failed, "constraint $(problem.constraints[bad].name) is not finite")

        feasible = all(g <= c.tolerance for (g, c) in zip(values, problem.constraints))
        return Evaluation(x, pfei, values, feasible, :ok, ""), ac
    catch e
        e isa InterruptException && rethrow()
        message = "$(typeof(e)): $(first(split(sprint(showerror, e), '\n')))"
        # TASOPT raises these for infeasible sizing states
        e isa Union{ErrorException, DomainError, ArgumentError} &&
            return failure(:failed, message)
        @warn "Unexpected $(typeof(e)) in evaluate" exception = (e, catch_backtrace())
        return failure(:error, message)
    end
end

# Values given to COBYLA for a failed evaluation: moderate, so that its linear models stay
# usable (converged PFEI is about 0.85-2.9)
const COBYLA_FAILED_PFEI = 5.0
const COBYLA_FAILED_CONSTRAINT = 1.0
# Nelder-Mead only ranks points: a failed evaluation must exceed any penalized PFEI
const NELDERMEAD_FAILED_OBJECTIVE = 1e10

struct OptimizationResult
    return_code::Symbol
    best::Union{Evaluation, Nothing}
    model::Union{TASOPT.aircraft, Nothing}  # aircraft of `best`
    history::Vector{Evaluation}             # evaluations of this run
    evaluations::Int                        # including those of resumed runs
    restarts::Int                           # optimizer restarts of this run
end

function write_history_header(io, problem)
    columns = ["eval", "restart", "pfei", "best_feasible_pfei", "feasible", "status", "message",
        ("g_" * c.name for c in problem.constraints)...,
        (v.name for v in problem.design_variables)..., "eval_time_s"]
    println(io, join(columns, ","))
    flush(io)
end

function write_history_row(io, number, restart, evaluation, best_feasible_pfei, eval_time_s)
    message = replace(evaluation.message, '"' => "\"\"", r"[\r\n]+" => " ")
    fields = [number, restart, evaluation.pfei, best_feasible_pfei, evaluation.feasible,
        evaluation.status, "\"$message\"", evaluation.constraint_values..., evaluation.x...,
        eval_time_s]
    println(io, join(fields, ","))
    flush(io)
end

mutable struct OptimizationRun
    problem::AircraftOptimizationProblem
    history_io::IOStream
    checkpoint_dir::String
    checkpoint_every::Int
    settings::Dict{String, Any}
    evaluations::Int                            # including those of resumed runs
    history::Vector{Evaluation}
    best::Union{Evaluation, Nothing}
    best_model::Union{TASOPT.aircraft, Nothing}
    best_saved::Bool
    last_x::Vector{Float64}                     # scaled point of the last evaluation
    exception::Any                              # raised inside an NLopt callback
    restart::Int                                # number of the current NLopt run, from 0
end

function save_best(run)
    (run.best === nothing || run.best_saved) && return
    file = run.best.feasible ? "best.jld2" : "best_marginal.jld2"
    write_checkpoint(joinpath(run.checkpoint_dir, file), Checkpoint(run.best_model,
        [v.name for v in run.problem.design_variables], run.best.x, run.best.pfei,
        run.best.feasible, [c.name for c in run.problem.constraints],
        run.best.constraint_values, run.evaluations, run.settings))
    run.best_saved = true
end

# Evaluation at `x_scaled`; objective and constraints at the same point share one evaluation
function evaluate_once!(run, x_scaled)
    x_scaled == run.last_x && return run.history[end]
    start_time = time()
    evaluation, model = evaluate(run.problem, decode_design_vector(run.problem, x_scaled))
    eval_time_s = time() - start_time
    run.evaluations += 1
    push!(run.history, evaluation)
    run.last_x = copy(x_scaled)

    # feasible designs rank above infeasible ones, then lower PFEI
    first_feasible = false
    if evaluation.status == :ok && (run.best === nothing ||
            (!evaluation.feasible, evaluation.pfei) < (!run.best.feasible, run.best.pfei))
        first_feasible = evaluation.feasible && (run.best === nothing || !run.best.feasible)
        run.best, run.best_model, run.best_saved = evaluation, model, false
    end
    best_feasible_pfei = run.best !== nothing && run.best.feasible ? run.best.pfei : NaN
    write_history_row(run.history_io, run.evaluations, run.restart, evaluation,
        best_feasible_pfei, eval_time_s)
    (first_feasible || length(run.history) % run.checkpoint_every == 0) && save_best(run)
    return evaluation
end

# NLopt turns an InterruptException in a callback into a normal stop: keep the exception
# so that optimize_design can rethrow it
function nlopt_callback(run, value)
    return (x_scaled, gradient) -> begin
        run.exception === nothing || throw(NLopt.ForcedStop())
        try
            return value(evaluate_once!(run, x_scaled))
        catch e
            run.exception = e
            rethrow()
        end
    end
end

"""
    optimize_design(problem; algorithm = :LN_COBYLA, maxeval = 5000, ftol_rel = 1e-6,
        start = nothing, history_file, checkpoint_dir, checkpoint_every = 250,
        restart_gain = 1e-3) -> OptimizationResult

Minimize the design-mission PFEI with `:LN_COBYLA` (explicit constraints) or
`:LN_NELDERMEAD` (penalized objective). Every evaluation is appended to `history_file`;
the best design is saved in `checkpoint_dir`.

`start` is `nothing` (initial values of the design variables), an `aircraft` (warm start
from its design-variable values) or a `Checkpoint` (resume, appending to `history_file`).
`maxeval` counts the evaluations of this run only.

Both algorithms can stop before an optimum. They are therefore restarted with their initial
steps: once, and then as long as the last restart lowered the objective by at least
`restart_gain` (relative). Nelder-Mead restarts at its minimizer, with the penalized objective;
COBYLA at the best design, with the PFEI of the best feasible design.
`restart_gain = Inf` disables restarts. `maxeval` is the total over all restarts.
"""
function optimize_design(problem; algorithm = :LN_COBYLA, maxeval = 5000, ftol_rel = 1e-6,
        start = nothing, history_file, checkpoint_dir, checkpoint_every = 250,
        restart_gain = 1e-3)
    algorithm in (:LN_COBYLA, :LN_NELDERMEAD) || error("Unsupported algorithm $algorithm")
    variables = problem.design_variables

    if start isa Checkpoint
        start.variable_names == [v.name for v in variables] ||
            error("Checkpoint design variables $(start.variable_names) differ from the problem's")
        x_start = start.x
    elseif start === nothing
        x_start = [v.initial for v in variables]
    else
        x_start = [clamp(v.getter(start), v.lower, v.upper) for v in variables]
    end

    mkpath(checkpoint_dir)
    mkpath(dirname(abspath(history_file)))
    append = start isa Checkpoint && isfile(history_file)
    previous_evaluations = append ? countlines(history_file) - 1 :
        start isa Checkpoint ? start.evaluations : 0
    history_io = open(history_file, append ? "a" : "w")
    try
        append || write_history_header(history_io, problem)
        settings = Dict{String, Any}("algorithm" => String(algorithm), "maxeval" => maxeval,
            "ftol_rel" => ftol_rel, "checkpoint_every" => checkpoint_every,
            "design_iter" => problem.design_iter, "restart_gain" => restart_gain)
        run = OptimizationRun(problem, history_io, checkpoint_dir, checkpoint_every,
            settings, previous_evaluations, Evaluation[], nothing, nothing, false,
            Float64[], nothing, 0)
        if start isa Checkpoint
            run.best = Evaluation(start.x, start.pfei, start.constraint_values,
                start.feasible, :ok, "")
            run.best_model, run.best_saved = start.ac, true
        end

        opt = Opt(algorithm, length(variables))
        opt.lower_bounds = zeros(length(variables))
        opt.upper_bounds = ones(length(variables))
        opt.initial_step = [v.initial_step / (v.upper - v.lower) for v in variables]
        opt.ftol_rel = ftol_rel
        if algorithm == :LN_COBYLA
            opt.min_objective = nlopt_callback(run,
                e -> e.status == :ok ? e.pfei : COBYLA_FAILED_PFEI)
            for (i, c) in enumerate(problem.constraints)
                inequality_constraint!(opt, nlopt_callback(run,
                        e -> e.status == :ok ? e.constraint_values[i] : COBYLA_FAILED_CONSTRAINT),
                    c.tolerance)
            end
        else
            payload_weight = problem.base_model.parm[imWpay, 1]
            opt.min_objective = nlopt_callback(run, e -> e.status != :ok ?
                NELDERMEAD_FAILED_OBJECTIVE :
                e.pfei + sum(c.penalty_weight * payload_weight * max(0, g)^2
                    for (c, g) in zip(problem.constraints, e.constraint_values); init = 0.0))
        end

        # round-off in the scaling can put a value on a bound just outside [0, 1]
        x_scaled = clamp.(encode_design_vector(problem, x_start), 0.0, 1.0)
        opt.maxeval = maxeval
        previous_objective = Inf    # of the run before, so at the start point of this one
        local return_code
        while true
            objective, x_scaled, return_code = NLopt.optimize(opt, x_scaled)
            run.exception === nothing || throw(run.exception)
            if algorithm == :LN_COBYLA && run.best !== nothing
                # COBYLA can return a point just outside the constraint tolerances
                x_scaled = clamp.(encode_design_vector(problem, run.best.x), 0.0, 1.0)
                objective = run.best.feasible ? run.best.pfei : Inf
            end
            gained = isfinite(objective) &&
                objective <= previous_objective * (1 - restart_gain)
            (isfinite(restart_gain) && return_code ∉ (:MAXEVAL_REACHED, :FORCED_STOP) &&
                (run.restart == 0 || gained)) || break
            remaining = maxeval - length(run.history)
            if remaining <= 0
                return_code = :MAXEVAL_REACHED
                break
            end
            previous_objective = objective
            run.restart += 1
            # NLopt also counts a start point that is not evaluated again
            opt.maxeval = remaining + (x_scaled == run.last_x)
        end
        save_best(run)
        return OptimizationResult(return_code, run.best, run.best_model, run.history,
            run.evaluations, run.restart)
    finally
        close(history_io)
    end
end

"""
    plot_history(history_file, figure_file)

Plot the PFEI of the converged designs and the best feasible PFEI against the evaluation
number. Very high PFEI values are left above the plotted range.
"""
function plot_history(history_file, figure_file)
    rows = CSV.File(history_file)
    converged = [r for r in rows if isfinite(r.pfei)]
    figure = plot(xlabel = "Evaluation", ylabel = "PFEI", legend = :topright)
    scatter!(figure, [r.eval for r in converged], [r.pfei for r in converged];
        label = "Converged designs", markersize = 2, markerstrokewidth = 0)
    plot!(figure, [r.eval for r in rows], [r.best_feasible_pfei for r in rows];
        label = "Best feasible", linewidth = 2)
    if !isempty(converged)
        pfei = sort([r.pfei for r in converged])
        lower = first(pfei)
        upper = min(last(pfei), 1.5 * pfei[cld(end, 2)])  # 1.5 times the median
        margin = 0.05 * max(upper - lower, 0.01 * lower)
        ylims!(figure, lower - margin, upper + margin)
    end
    savefig(figure, figure_file)
end
