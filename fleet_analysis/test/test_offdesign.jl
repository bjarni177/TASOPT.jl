# Fixtures (sized_baseline, model_snapshot, changed_paths) come from test_optimization.jl
off_columns = (:range_nmi, :range_m, :payload_N, :pfei, :fuel_burned_N, :fuel_N, :WTO_N,
    :cruise_altitude_m, :cruise_CL, :cruise_distance_m, :max_altitude_m, :climb_rate_m_s,
    :feasible, :converged, :negative_cruise, :above_ceiling, :message)
result_columns = off_columns[4:12]

design_range_m = sized_baseline.parm[imRange, 1]
design_range_nmi = design_range_m / 1852
rows = offdesign_sweep(sized_baseline)  # 250 nmi steps
row_at(nmi) = only(filter(r -> isapprox(r.range_nmi, nmi), rows))

function expect_pfei_identity(row, ac)
    @test row.fuel_burned_N ≈ row.fuel_N / (1 + ac.parg[igfreserve])
    @test row.pfei ≈ row.fuel_burned_N / TASOPT.gee * ac.parg[igLHVfuel] / (row.payload_N * row.range_m)
end

function expect_no_mission(row)
    @test !row.converged
    @test all(isnan(row[name]) for name in result_columns)
    @test !row.feasible && !row.negative_cruise && !row.above_ceiling
end

@testset "off-design range grid" begin
    @test [r.range_nmi for r in rows] ≈ collect(250.0:250.0:design_range_nmi)  # multiple of the step
    @test [r.range_nmi for r in offdesign_sweep(sized_baseline; step_nmi = 2000)] ≈ [2000, design_range_nmi]
    @test [r.range_nmi for r in offdesign_sweep(sized_baseline; step_nmi = 5000)] ≈ [design_range_nmi]
    # multiple of the step up to round-off
    @test [r.range_nmi for r in offdesign_sweep(sized_baseline; step_nmi = prevfloat(1000.0))] ≈ [1000, 2000, 3000]
    @test all(keys(r) == off_columns for r in rows)
    @test all(r.range_m ≈ r.range_nmi * 1852 for r in rows)
    @test all(r.payload_N == sized_baseline.parm[imWpay, 1] for r in rows)
end

@testset "off-design mission results" begin
    for row in rows
        @test row.converged && row.message == ""
        expect_pfei_identity(row, sized_baseline)
    end

    design = rows[end]
    @test design.pfei ≈ sized_baseline.parm[imPFEI, 1] rtol = 5e-3
    @test design.WTO_N ≈ sized_baseline.parg[igWMTO] rtol = 5e-3
    @test design.fuel_N > sized_baseline.parg[igWfmax] + 1
    @test !design.feasible
    @test row_at(1000).feasible
    @test row_at(250).negative_cruise && row_at(250).feasible
    @test !row_at(500).negative_cruise

    # column definitions, against the same mission flown directly
    ac = deepcopy(sized_baseline)
    ac.parm = repeat(ac.parm[:, 1:1], 1, 2)
    ac.para = repeat(ac.para[:, :, 1:1], 1, 1, 2)
    ac.pare = repeat(ac.pare[:, :, 1:1], 1, 1, 2)
    ac.parm[imRange, 2] = 1000 * 1852
    @test fly_mission!(ac, 2; opt_prescribed_cruise_parameter = "CL", printTO = false)
    row = row_at(1000)
    @test row.pfei ≈ ac.parm[imPFEI, 2]
    @test row.fuel_N ≈ ac.parm[imWfuel, 2]
    @test row.WTO_N ≈ ac.parm[imWTO, 2]
    @test row.cruise_altitude_m ≈ ac.para[iaalt, ipcruise1, 2]
    @test row.cruise_CL ≈ ac.para[iaCL, ipcruise1, 2]
    @test row.cruise_distance_m ≈ ac.para[iaRange, ipcruisen, 2] - ac.para[iaRange, ipcruise1, 2]
    @test row.max_altitude_m ≈ maximum(ac.para[iaalt, :, 2])
    @test row.climb_rate_m_s ≈ ac.para[iagamV, ipclimbn, 2] * ac.pare[ieu0, ipclimbn, 2]
end

@testset "off-design ceiling flag" begin
    @test !any(r.above_ceiling for r in rows)  # default 12500 m
    low = offdesign_sweep(sized_baseline; step_nmi = 1000, ceiling = 12225.0)
    @test [r.above_ceiling for r in low] == [r.max_altitude_m > 12225 for r in low]
    @test [r.above_ceiling for r in low] == [true, true, false]
    @test [r.feasible for r in low] == [row_at(r.range_nmi).feasible for r in low]
end

@testset "off-design failed missions" begin
    # design range far beyond what the weight loop can converge
    too_far = deepcopy(sized_baseline)
    too_far.parm[imRange, 1] = 18000 * 1852
    far_rows = offdesign_sweep(too_far; step_nmi = 6000)
    @test [r.converged for r in far_rows] == [true, false, false]
    for row in far_rows[2:end]
        expect_no_mission(row)
        @test row.message == "mission did not converge"
        @test row.range_nmi > 6000 && row.payload_N == too_far.parm[imWpay, 1]
    end

    throwing = deepcopy(sized_baseline)
    throwing.para[iaCL, ipclimb1+1:ipdescentn-1, 1] .= 3.0  # DomainError inside the mission
    thrown_rows = offdesign_sweep(throwing; step_nmi = 2000)
    @test length(thrown_rows) == 2
    for row in thrown_rows
        expect_no_mission(row)
        @test occursin("DomainError", row.message) && !occursin('\n', row.message)
    end

    other_error = deepcopy(sized_baseline)
    other_error.para[iaCL, ipcruise1, 1] = -0.5  # root finder failure, not a sizing-state error
    err = try offdesign_sweep(other_error; step_nmi = 1000) catch e; e end
    @test nameof(typeof(err)) == :ConvergenceFailed  # Roots type, not an Exception subtype

    path = joinpath(mktempdir(), "offdesign.csv")
    written = [rows[1], far_rows[end]]
    CSV.write(path, written)
    table = CSV.File(path)
    @test Tuple(propertynames(table)) == off_columns
    for (read_row, row) in zip(table, written), name in off_columns
        # CSV.jl reads an empty string as missing
        @test isequal(coalesce(read_row[name], ""), row[name])
    end
end

@testset "off-design sweep leaves the aircraft unchanged" begin
    before = model_snapshot(sized_baseline)
    offdesign_sweep(sized_baseline; step_nmi = 2000)
    @test changed_paths(before, model_snapshot(sized_baseline)) == String[]

    # liquid hydrogen with a regenerative heat exchanger and a fuselage tank
    cryo = read_aircraft_model(joinpath(TASOPT.__TASOPTroot__, "../example/cryo_input.toml"))
    @test size_aircraft!(cryo; iter = 50, printiter = false)
    @test !isempty(cryo.engine.heat_exchangers)
    unchanged_parts(ac) = (repr([hx.HXgas_mission for hx in ac.engine.heat_exchangers]), repr(ac.fuse_tank))
    before, parts_before = model_snapshot(cryo), unchanged_parts(cryo)
    cryo_rows = offdesign_sweep(cryo; step_nmi = 5000)
    @test only(cryo_rows).converged
    @test only(cryo_rows).pfei ≈ cryo.parm[imPFEI, 1] rtol = 5e-3
    expect_pfei_identity(only(cryo_rows), cryo)
    @test changed_paths(before, model_snapshot(cryo)) == String[]
    @test unchanged_parts(cryo) == parts_before
end
