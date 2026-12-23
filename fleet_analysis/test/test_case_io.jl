checkpoint_fields(c) = (c.variable_names, c.x, c.pfei, c.feasible, c.constraint_names,
    c.constraint_values, c.evaluations, c.settings)

@testset "checkpoint file" begin
    dir = mktempdir()
    path = joinpath(dir, "best.jld2")
    variables = [v.name for v in baseline_problem.design_variables]
    limits = [c.name for c in baseline_problem.constraints]
    evaluation, model = evaluate(baseline_problem, baseline_x)

    first_checkpoint = Checkpoint(baseline, variables, baseline_x, 2.5, true, limits,
        zeros(length(limits)), 3, Dict{String, Any}("maxeval" => 10))
    write_checkpoint(path, first_checkpoint)
    checkpoint = Checkpoint(model, variables, baseline_x, evaluation.pfei, false, limits,
        evaluation.constraint_values, 17, Dict{String, Any}("algorithm" => "LN_COBYLA",
        "maxeval" => 30, "ftol_rel" => 1e-6, "checkpoint_every" => 250, "design_iter" => 50))
    write_checkpoint(path, checkpoint)  # replaces the existing file
    @test readdir(dir) == ["best.jld2"]

    loaded = read_checkpoint(path)
    @test loaded isa Checkpoint
    @test checkpoint_fields(loaded) == checkpoint_fields(checkpoint)
    @test changed_paths(model_snapshot(model), model_snapshot(loaded.ac)) == String[]

    reloaded = quickload_aircraft(path)
    @test changed_paths(model_snapshot(model), model_snapshot(reloaded)) == String[]
    size_aircraft!(reloaded; iter = 50, printiter = false)
    @test reloaded.parm[imPFEI, 1] ≈ evaluation.pfei rtol = 1e-6
end
