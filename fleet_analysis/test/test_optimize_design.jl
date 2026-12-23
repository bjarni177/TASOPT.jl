using CSV, NLopt

history_columns(problem) = [:eval, :restart, :pfei, :best_feasible_pfei, :feasible, :status, :message,
    [Symbol("g_", c.name) for c in problem.constraints]...,
    [Symbol(v.name) for v in problem.design_variables]..., :eval_time_s]
read_history(path) = collect(CSV.File(path))
row_x(problem, row) = Float64[row[Symbol(v.name)] for v in problem.design_variables]

# Feasible row with the lowest PFEI, else the converged row with the lowest PFEI
function best_row(rows)
    candidates = filter(r -> r.feasible == true, rows)
    isempty(candidates) && (candidates = filter(r -> r.status == "ok", rows))
    return candidates[argmin([r.pfei for r in candidates])]
end

# Running minimum of the PFEI over the feasible rows, NaN before the first one
function running_best(rows, incumbent = Inf)
    return map(rows) do r
        r.feasible == true && (incumbent = min(incumbent, r.pfei))
        isfinite(incumbent) ? incumbent : NaN
    end
end

# `problem` calling `observe()` once in every converged evaluation
function observed_problem(problem, observe)
    c = problem.constraints[1]
    observed = OptimizationConstraint(c.name, ac -> (observe(); c.func(ac)), c.tolerance, c.penalty_weight)
    return build_problem(problem.base_model, problem.design_variables,
        [observed; problem.constraints[2:end]])
end

# Run with its history file and checkpoints in `dir`
function run_in(dir, problem; algorithm = :LN_NELDERMEAD, kwargs...)
    return optimize_design(problem; algorithm, history_file = joinpath(dir, "history.csv"),
        checkpoint_dir = dir, kwargs...)
end

function expect_best_of(result, problem, rows)
    best = best_row(rows)
    @test result.best.pfei ≈ best.pfei
    @test result.best.x ≈ row_x(problem, best)
    @test result.best.feasible == best.feasible
    @test result.model.parm[imPFEI, 1] == result.best.pfei
end

@testset "smoke run $algorithm" for algorithm in (:LN_COBYLA, :LN_NELDERMEAD)
    dir = mktempdir()
    result = run_in(dir, baseline_problem; algorithm, maxeval = 30)
    rows = read_history(joinpath(dir, "history.csv"))
    @test propertynames(rows[1]) == history_columns(baseline_problem)
    @test 1 < length(rows) <= 30
    @test length(rows) == result.evaluations == length(result.history)
    @test [r.eval for r in rows] == 1:length(rows)
    @test row_x(baseline_problem, rows[1]) ≈ baseline_x
    @test all(r -> r.eval_time_s >= 0, rows)
    expect_best_of(result, baseline_problem, rows)
end

# Two wing variables and a span limit 0.3 m under the baseline span: the start is infeasible
wing_names = ("wing_aspect_ratio", "wing_sweep")
wing_toml = edited_toml(s -> filter!(d -> d["name"] in wing_names, s), variables_toml)
function span_limit_toml(limit)
    return edited_toml(limits_toml) do s
        filter!(d -> d["name"] == "max_span", s)
        s[1]["limit"] = limit
    end
end
wing_problem = build_problem(baseline, design_variables(wing_toml, baseline),
    constraints(span_limit_toml(sized_baseline.wing.layout.span - 0.3)))

feasible_dir = mktempdir()

@testset "run reaching feasibility" begin
    best_file = joinpath(feasible_dir, "best.jld2")
    saved_pfei = Float64[]  # PFEI in best.jld2 while each evaluation runs
    observed = observed_problem(wing_problem,
        () -> push!(saved_pfei, isfile(best_file) ? read_checkpoint(best_file).pfei : NaN))
    result = run_in(feasible_dir, observed; maxeval = 30, checkpoint_every = 1000)
    rows = read_history(joinpath(feasible_dir, "history.csv"))

    first_feasible = findfirst(r -> r.feasible == true, rows)
    @test first_feasible !== nothing && first_feasible > 1
    @test count(r -> r.feasible == true, rows) > 1
    @test all(r -> r.status == "ok", rows)
    @test isequal([r.best_feasible_pfei for r in rows], running_best(rows))
    expect_best_of(result, wing_problem, rows)
    # written at the first feasible design, then not replaced before the end
    @test isequal(saved_pfei,
        [i <= first_feasible ? NaN : rows[first_feasible].pfei for i in eachindex(rows)])

    checkpoint = read_checkpoint(best_file)
    @test checkpoint.feasible
    @test checkpoint.pfei == result.best.pfei
    @test checkpoint.x == result.best.x
    @test checkpoint.ac.parm[imPFEI, 1] == result.best.pfei
    @test checkpoint.variable_names == collect(wing_names)
    @test checkpoint.constraint_names == ["max_span"]
    @test checkpoint.constraint_values == result.best.constraint_values
    @test first_feasible <= checkpoint.evaluations <= length(rows)
    @test issubset(["algorithm", "maxeval", "ftol_rel", "checkpoint_every", "design_iter",
        "restart_gain"], keys(checkpoint.settings))
    @test !isfile(joinpath(feasible_dir, "best_marginal.jld2"))

    stopped_dir = mktempdir()
    run_in(stopped_dir, wing_problem; maxeval = first_feasible, checkpoint_every = 1000)
    @test read_checkpoint(joinpath(stopped_dir, "best.jld2")).pfei ≈ rows[first_feasible].pfei
end

@testset "no feasible design" begin
    dir = mktempdir()
    problem = build_problem(baseline, wing_problem.design_variables, constraints(span_limit_toml(5.0)))
    marginal_file = joinpath(dir, "best_marginal.jld2")
    saved = Bool[]
    result = run_in(dir, observed_problem(problem, () -> push!(saved, isfile(marginal_file)));
        maxeval = 8, checkpoint_every = 3)
    rows = read_history(joinpath(dir, "history.csv"))

    @test !result.best.feasible
    @test all(r -> r.feasible == false && isnan(r.best_feasible_pfei), rows)
    expect_best_of(result, problem, rows)
    @test saved == [i > 3 for i in eachindex(rows)]
    @test !isfile(joinpath(dir, "best.jld2"))
    checkpoint = read_checkpoint(marginal_file)
    @test !checkpoint.feasible
    @test checkpoint.pfei == result.best.pfei
    @test checkpoint.x == result.best.x
end

@testset "resume from checkpoint" begin
    checkpoint = read_checkpoint(joinpath(feasible_dir, "best.jld2"))
    dir = mktempdir()
    history_file = joinpath(dir, "history.csv")
    cp(joinpath(feasible_dir, "history.csv"), history_file)
    previous = length(read_history(history_file))
    result = run_in(dir, wing_problem; start = checkpoint, maxeval = previous + 8)
    rows = read_history(history_file)
    new_rows = rows[previous+1:end]

    @test !isempty(new_rows)
    @test [r.eval for r in rows] == 1:length(rows)
    @test result.evaluations == length(rows)
    @test length(result.history) == length(new_rows)
    @test count(startswith("eval,"), eachline(history_file)) == 1
    @test row_x(wing_problem, new_rows[1]) ≈ checkpoint.x
    @test new_rows[1].restart == 0  # numbered per session
    @test [r.best_feasible_pfei for r in new_rows] ≈ running_best(new_rows, checkpoint.pfei)
    @test result.best.pfei <= checkpoint.pfei

    # No history file, and an incumbent that no design can beat
    unbeatable = Checkpoint(checkpoint.ac, checkpoint.variable_names, checkpoint.x, 0.1, true,
        checkpoint.constraint_names, checkpoint.constraint_values, 100, checkpoint.settings)
    dir = mktempdir()
    result = run_in(dir, wing_problem; start = unbeatable, maxeval = 108)
    rows = read_history(joinpath(dir, "history.csv"))
    @test propertynames(rows[1]) == history_columns(wing_problem)
    @test [r.eval for r in rows] == 100 .+ (1:length(rows))
    @test result.evaluations == 100 + length(rows)
    @test all(r -> r.best_feasible_pfei == 0.1, rows)
    @test result.best.pfei == 0.1
    @test result.best.x == checkpoint.x
    @test result.best.feasible
    @test result.model.parm[imPFEI, 1] == checkpoint.ac.parm[imPFEI, 1]

    renamed = Checkpoint(checkpoint.ac, ["wing_aspect_ratio", "bpr"], checkpoint.x, checkpoint.pfei,
        true, checkpoint.constraint_names, checkpoint.constraint_values, 1, checkpoint.settings)
    @test_throws ErrorException run_in(mktempdir(), wing_problem; start = renamed, maxeval = 2)
end

@testset "warm start from an aircraft" begin
    start = deepcopy(baseline)
    start.wing.layout.AR = 5.0  # below the lower bound
    start.wing.layout.sweep = 27.0
    start.parm[imRange, 1] *= 0.5
    start.htail.layout.AR = 4.0
    dir = mktempdir()
    run_in(dir, wing_problem; start, maxeval = 2)
    row = read_history(joinpath(dir, "history.csv"))[1]
    @test row_x(wing_problem, row) ≈ [6.0, 27.0]
    expected = evaluate(wing_problem, [6.0, 27.0])[1]
    @test expected.status == :ok
    @test row.pfei ≈ expected.pfei
end

# A first step of 5 in bypass ratio leads to designs that fail to size
bpr_toml = edited_toml(variables_toml) do s
    filter!(d -> d["name"] == "bpr", s)
    s[1]["initial_step"] = 5.0
end
bpr_problem = build_problem(baseline, design_variables(bpr_toml, baseline), wing_problem.constraints)

@testset "failed evaluations $algorithm" for algorithm in (:LN_COBYLA, :LN_NELDERMEAD)
    dir = mktempdir()
    result = run_in(dir, bpr_problem; algorithm, maxeval = 10)
    rows = read_history(joinpath(dir, "history.csv"))
    failed = filter(r -> r.status == "failed", rows)
    @test !isempty(failed)
    @test all(r -> isnan(r.pfei) && isnan(r.g_max_span) && !ismissing(r.message), failed)
    @test length(rows) == result.evaluations
    expect_best_of(result, bpr_problem, rows)
end

@testset "unsupported algorithm" begin
    @test_throws ErrorException run_in(mktempdir(), wing_problem; algorithm = :LD_SLSQP, maxeval = 2)
end

# Objective ranked by Nelder-Mead, from a history row
function penalized(problem, row)
    row.status == "ok" || return 1e10
    payload = problem.base_model.parm[imWpay, 1]
    return row.pfei + sum(c.penalty_weight * payload * max(0, row[Symbol("g_", c.name)])^2
        for c in problem.constraints)
end

# Restarts are numbered in order, start at the best point of the run before, and follow the
# gain rule: the first run is always restarted, later ones only after a large enough gain
function expect_restarts(result, problem, rows; restart_gain)
    numbers = [r.restart for r in rows]
    @test issorted(numbers)
    @test unique(numbers) == 0:result.restarts
    best_value, best_x = penalized(problem, rows[1]), row_x(problem, rows[1])
    steps = [v.initial_step for v in problem.design_variables]
    for k in 0:result.restarts
        run_rows = filter(r -> r.restart == k, rows)
        if k > 0
            # the new simplex: the start point, then one variable moved by its initial step
            moved = abs.(row_x(problem, run_rows[1]) .- best_x)
            @test count(>(1e-8), moved) <= 1
            @test all(moved .<= steps .+ 1e-8)
        end
        start_value = k == 0 ? penalized(problem, rows[1]) : best_value
        for r in run_rows
            value = penalized(problem, r)
            value < best_value && ((best_value, best_x) = (value, row_x(problem, r)))
        end
        gained = (start_value - best_value) / start_value >= restart_gain
        if k < result.restarts
            k > 0 && @test gained
        elseif result.return_code != :MAXEVAL_REACHED && k > 0
            @test !gained
        end
    end
end

# Run of `problem` in a new folder, with its history rows
function restart_run(problem; kwargs...)
    dir = mktempdir()
    result = run_in(dir, problem; kwargs...)
    return result, read_history(joinpath(dir, "history.csv"))
end

# a loose tolerance stops Nelder-Mead early
early_stop = (ftol_rel = 0.1, maxeval = 60)
single_result, single_rows = restart_run(wing_problem; early_stop..., restart_gain = Inf)

@testset "no restarts equals a single NLopt run" begin
    @test single_result.restarts == 0
    @test all(r -> r.restart == 0, single_rows)
    @test single_result.return_code == :FTOL_REACHED

    visited = Vector{Float64}[]
    function objective(x_scaled, gradient)
        x = decode_design_vector(wing_problem, x_scaled)
        isempty(visited) || visited[end] != x || return last_value[]
        push!(visited, x)
        evaluation = evaluate(wing_problem, x)[1]
        payload = wing_problem.base_model.parm[imWpay, 1]
        last_value[] = evaluation.status != :ok ? 1e10 : evaluation.pfei +
            sum(c.penalty_weight * payload * max(0, g)^2
                for (c, g) in zip(wing_problem.constraints, evaluation.constraint_values))
    end
    last_value = Ref(NaN)
    variables = wing_problem.design_variables
    opt = NLopt.Opt(:LN_NELDERMEAD, length(variables))
    opt.lower_bounds = zeros(length(variables))
    opt.upper_bounds = ones(length(variables))
    opt.initial_step = [v.initial_step / (v.upper - v.lower) for v in variables]
    opt.ftol_rel = early_stop.ftol_rel
    opt.maxeval = early_stop.maxeval
    opt.min_objective = objective
    NLopt.optimize(opt, encode_design_vector(wing_problem, [v.initial for v in variables]))

    @test length(visited) == length(single_rows)
    @test all(row_x(wing_problem, row) ≈ x for (row, x) in zip(single_rows, visited))
end

@testset "restarts after an early stop" begin
    result, rows = restart_run(wing_problem; early_stop...)  # default restart_gain
    @test result.restarts >= 1
    n = length(single_rows)
    @test [row_x(wing_problem, r) for r in rows[1:n]] == [row_x(wing_problem, r) for r in single_rows]
    @test rows[n+1].restart == 1
    @test length(rows) == result.evaluations == length(result.history) <= early_stop.maxeval
    @test [r.eval for r in rows] == 1:length(rows)
    expect_restarts(result, wing_problem, rows; restart_gain = 1e-3)
    # best never gets worse
    @test isequal([r.best_feasible_pfei for r in rows], running_best(rows))
    expect_best_of(result, wing_problem, rows)

    # no gain can reach 10: only the restart that the first run always gets
    once, once_rows = restart_run(wing_problem; early_stop..., restart_gain = 10.0)
    @test once.restarts == 1
    expect_restarts(once, wing_problem, once_rows; restart_gain = 10.0)
end

@testset "evaluation budget is the total over restarts" begin
    n = length(single_rows)
    result, rows = restart_run(wing_problem; early_stop..., maxeval = n + 3)
    @test result.restarts == 1
    @test n + 2 <= length(rows) <= n + 3
    @test result.return_code == :MAXEVAL_REACHED

    result, rows = restart_run(wing_problem; early_stop..., maxeval = n)
    @test result.restarts == 0
    @test length(rows) == n
    @test result.return_code == :MAXEVAL_REACHED

    for maxeval in (7, 12)
        @test length(restart_run(wing_problem; ftol_rel = 0.5, maxeval)[2]) <= maxeval
    end
end

@testset "COBYLA restarts at the best feasible design" begin
    settings = (algorithm = :LN_COBYLA, ftol_rel = 0.1, maxeval = 60)
    plain, plain_rows = restart_run(wing_problem; settings..., restart_gain = Inf)
    @test plain.restarts == 0
    @test all(r -> r.restart == 0, plain_rows)

    result, rows = restart_run(wing_problem; settings...)  # default restart_gain
    n = length(plain_rows)
    @test [row_x(wing_problem, r) for r in rows[1:n]] == [row_x(wing_problem, r) for r in plain_rows]
    @test result.restarts >= 1
    @test unique([r.restart for r in rows]) == 0:result.restarts
    @test length(rows) == result.evaluations <= settings.maxeval
    expect_best_of(result, wing_problem, rows)
    ends = [findlast(r -> r.restart == k, rows) for k in 0:result.restarts]
    best = [running_best(rows)[e] for e in ends]
    for k in 1:result.restarts
        # a start point that was the last one evaluated is not evaluated again
        first_x = row_x(wing_problem, rows[ends[k]+1])
        start = best_row(rows[1:ends[k]])
        moved = abs.(first_x .- row_x(wing_problem, start))
        @test start.feasible == true
        @test count(>(1e-8), moved) <= 1
        # all but the last restart gained enough
        k < result.restarts && @test isnan(best[k]) || best[k+1] <= best[k] * (1 - 1e-3)
    end
    result.return_code == :MAXEVAL_REACHED || @test best[end] > best[end-1] * (1 - 1e-3)

    result, rows = restart_run(wing_problem; settings..., maxeval = n + 3)
    @test length(rows) <= n + 3
    @test result.return_code == :MAXEVAL_REACHED

    # no feasible design: no gain, so one restart only
    limits = edited_toml(limits_toml) do s
        filter!(d -> d["name"] == "max_span", s)
        s[1]["limit"] = 5.0
    end
    hopeless = build_problem(baseline, wing_problem.design_variables, constraints(limits))
    result, rows = restart_run(hopeless; settings..., maxeval = 200)
    @test !result.best.feasible
    @test result.restarts == 1
    @test length(rows) < 200
end

@testset "COBYLA is the default algorithm" begin
    dir = mktempdir()
    files = (history_file = joinpath(dir, "history.csv"), checkpoint_dir = dir)
    default = optimize_design(wing_problem; files..., maxeval = 8)
    cobyla = restart_run(wing_problem; algorithm = :LN_COBYLA, maxeval = 8)[1]
    @test [e.x for e in default.history] == [e.x for e in cobyla.history]
end

@testset "restarts with failed evaluations" begin
    start = deepcopy(baseline)
    start.pare[ieBPR, ipcruise1, 1] = 10.0  # fails to size
    # a first step this large goes to the lower bound, which sizes
    wide_toml = edited_toml(bpr_toml) do s
        s[1]["initial_step"] = 12.0
    end
    wide_problem = build_problem(baseline, design_variables(wide_toml, baseline),
        wing_problem.constraints)
    result, rows = restart_run(wide_problem; start, ftol_rel = 0.1, maxeval = 40)
    @test rows[1].status == "failed"
    @test result.best !== nothing
    @test result.restarts >= 1
    expect_restarts(result, wide_problem, rows; restart_gain = 1e-3)

    # nothing converges: no gain, so one restart only
    never = build_problem(baseline, wing_problem.design_variables, wing_problem.constraints;
        design_iter = 1)
    result, rows = restart_run(never; maxeval = 100)
    @test result.best === nothing
    @test result.restarts == 1
    @test length(rows) < 100
end
