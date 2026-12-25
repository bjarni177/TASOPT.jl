# uses `sized_baseline` and `model_snapshot` of test_optimization.jl

@testset "hot-day takeoff" begin
    ac = sized_baseline
    before = model_snapshot(ac)

    design_day = hot_day_takeoff(ac, ac.parm[imT0TO, 1])
    @test design_day.field_length ≈ ac.parm[imlBF, 1] rtol = 1e-8
    # the sizing's gradient is with the gear down
    gear_drag = 0.5 * ac.pare[ierho0, iprotate, 1] * ac.pare[ieu0, iptakeoff, 1]^2 *
        ac.wing.layout.S * ac.parg[igCDgear]
    @test design_day.climb_gradient - gear_drag / ac.parm[imWTO, 1] ≈
        sin(ac.parm[imgamVBF, 1]) atol = 1e-10

    days = [hot_day_takeoff(ac, T) for T in (288.2, 303.15, 313.15)]
    @test all(diff([d.field_length for d in days]) .> 0)
    @test all(diff([d.climb_gradient for d in days]) .< 0)
    # thinner air alone gives about 5 %, so this needs the recalculated engine
    @test days[2].field_length > 1.1 * days[1].field_length
    @test days[end].climb_gradient < 0.01  # not clipped at 1 % as in `takeoff!`

    @test changed_paths(before, model_snapshot(ac)) == String[]
end
