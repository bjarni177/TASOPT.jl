@testset "mission" verbose=true begin

    ac = load_default_model()
    @test size_aircraft!(ac; printiter=false) === true
    @test all(ac.is_sized)

    #a. verify that fly_mission!() produces same results as size_aircraft!() call
    pfei_sizecall = ac.parm[imPFEI, 1]

    @test fly_mission!(ac, 1; printTO=false) === true
    pfei_missioncall = ac.parm[imPFEI, 1]
    @test pfei_sizecall ≈ pfei_missioncall

    #b. weight loop stopped before convergence
    @test fly_mission!(deepcopy(ac), 1; itermax=1, printTO=false) === false

    #c. update_WMTO!() reports whether the weight fractions are valid
    @test TASOPT.update_WMTO!(deepcopy(ac), 0.5) === true

    ac_heavy = deepcopy(ac)
    ac_heavy.parg[igWeng] = 2 * ac_heavy.parg[igWMTO] #low relaxation keeps WMTO below the engine weight
    @test (@test_logs (:error, r"fsum") TASOPT.update_WMTO!(ac_heavy, 0.1)) === false
end

@testset "size_aircraft! convergence flag" begin
    ac = load_default_model()
    @test size_aircraft!(ac; iter=3, printiter=false) === false
    @test all(ac.is_sized)

    #weight loop converges, but an engine point fails at this aspect ratio
    ac = load_default_model()
    ac.wing.layout.AR = 14.0
    @test size_aircraft!(ac; printiter=false) === false
    @test any(>(0), ac.pare[ieConvFail, :, 1])
    @test all(ac.is_sized)

    #caps do not fit in the sparbox in the first weight iteration only
    ac = load_default_model()
    ac.wing.layout.AR = 12.0
    ac.wing.layout.ηs = 0.4
    ac.wing.outboard.cross_section.thickness_to_chord = 0.08
    ac.wing.inboard.cross_section.thickness_to_chord = 0.14
    ac_first = deepcopy(ac)
    size_aircraft!(ac_first; iter=1, printiter=false)
    @test !TASOPT.structures.caps_fit_in_box(ac_first.wing)
    @test size_aircraft!(ac; iter=60, printiter=false) === true
    @test TASOPT.structures.caps_fit_in_box(ac.wing)
end

#mission 2 of a copy of `ac`: the design mission with another range and payload
function off_design_model(ac, range_nmi, payload_fraction)
    model = deepcopy(ac)
    model.parm[:, 2] .= model.parm[:, 1]
    model.para[:, :, 2] .= model.para[:, :, 1]
    model.pare[:, :, 2] .= model.pare[:, :, 1]
    model.parm[imRange, 2] = range_nmi * 1852
    model.parm[imWpay, 2] *= payload_fraction
    return model
end

@testset "maximum cruise altitude" begin
    ac = load_default_model()
    size_aircraft!(ac; printiter=false)
    limit = 41000 * 0.3048
    cl_points = ipclimb1+1:ipdescentn-1

    off_design(range_nmi, payload_fraction) = off_design_model(ac, range_nmi, payload_fraction)
    fly!(model; kwargs...) = fly_mission!(model, 2;
        opt_prescribed_cruise_parameter="CL", printTO=false, kwargs...)
    top(model) = maximum(model.para[iaalt, ipcruise1:ipcruisen, 2])
    mission_arrays(model) = (model.parm[:, 2], model.para[:, :, 2], model.pare[:, :, 2])

    @testset "$range_nmi nmi, payload fraction $fraction" for (range_nmi, fraction) in
            ((500, 0.5), (1000, 0.6))
        free = off_design(range_nmi, fraction)
        @test fly!(free)
        @test top(free) > limit + 100

        unlimited = off_design(range_nmi, fraction)
        @test fly!(unlimited; max_cruise_altitude=Inf)
        @test isequal(mission_arrays(unlimited), mission_arrays(free))

        #a limit above the highest altitude changes nothing
        high = off_design(range_nmi, fraction)
        @test fly!(high; max_cruise_altitude=top(free) + 100)
        #(to round-off: early weight iterations may exceed the limit)
        @test high.para[iaCL, :, 2] == free.para[iaCL, :, 2]
        @test high.parm[imPFEI, 2] ≈ free.parm[imPFEI, 2] rtol=1e-7
        @test high.para[iaalt, :, 2] ≈ free.para[iaalt, :, 2] rtol=1e-7

        limited = off_design(range_nmi, fraction)
        @test fly!(limited; max_cruise_altitude=limit) #true: weight and altitude converged
        @test top(limited) ≈ limit atol=0.1
        CL = limited.para[iaCL, ipcruise1, 2]
        @test CL < free.para[iaCL, ipcruise1, 2]

        #lift equals weight (less buoyancy) at the start of cruise
        ρ0 = limited.pare[ierho0, ipcruise1, 2]
        ρcab = max(limited.parg[igpcabin], limited.pare[iep0, ipcruise1, 2]) / (TASOPT.RSL * TASOPT.TSL)
        weight = limited.parg[igWMTO] * limited.para[iafracW, ipcruise1, 2] +
            (ρcab - ρ0) * TASOPT.gee * limited.parg[igcabVol]
        lift = 0.5 * ρ0 * limited.pare[ieu0, ipcruise1, 2]^2 * limited.wing.layout.S * CL
        @test lift ≈ weight rtol=1e-4

        #the same CL prescribed without a limit
        prescribed = off_design(range_nmi, fraction)
        prescribed.para[iaCL, cl_points, 2] .*= CL / ac.para[iaCL, ipcruise1, 1]
        @test fly!(prescribed)
        @test prescribed.parm[imPFEI, 2] ≈ limited.parm[imPFEI, 2] rtol=1e-6
        @test top(prescribed) ≈ top(limited) rtol=1e-6
    end

    @test_throws ArgumentError fly_mission!(off_design(500, 0.5), 2;
        opt_prescribed_cruise_parameter="altitude", max_cruise_altitude=limit, printTO=false)
end

@testset "short missions" begin
    ac = load_default_model()
    size_aircraft!(ac; printiter=false)
    fly!(model; parameter="CL", kwargs...) = fly_mission!(model, 2;
        opt_prescribed_cruise_parameter=parameter, printTO=false, kwargs...)
    function flown(range_nmi; parameter="CL")
        model = off_design_model(ac, range_nmi, 1.0)
        @test fly!(model; parameter)
        return model
    end
    cruise_distance(model) = model.para[iaRange, ipcruisen, 2] - model.para[iaRange, ipcruise1, 2]
    top(model) = model.para[iaalt, ipcruise1, 2]

    long_tops = Dict(parameter => top(flown(1000; parameter)) for parameter in ("CL", "altitude"))
    short_tops = Dict{Tuple{Int, String}, Float64}()
    @testset "$range_nmi nmi, prescribed $parameter" for (range_nmi, parameter) in
            ((50, "CL"), (150, "CL"), (150, "altitude"))
        model = flown(range_nmi; parameter)
        @test cruise_distance(model) ≈ 0 atol=1
        @test model.para[iaRange, ipdescentn, 2] ≈ range_nmi * 1852
        @test maximum(model.para[iaalt, :, 2]) ≈ top(model) atol=1
        @test top(model) < long_tops[parameter]
        @test model.para[iaMach, ipcruise1, 2] < ac.para[iaMach, ipcruise1, 1]
        parameter == "CL" && @test model.para[iaCL, ipcruise1, 2] == ac.para[iaCL, ipcruise1, 1]
        short_tops[(range_nmi, parameter)] = top(model)
    end
    @test short_tops[(50, "CL")] < short_tops[(150, "CL")]

    #the climb is not throttled back to the level-flight setting at the lower altitude
    @test flown(100).pare[ieTt4, ipclimbn, 2] ≈ flown(400).pare[ieTt4, ipclimbn, 2] atol=2

    #fuel burn is continuous where the cruise segment disappears, at range R0
    R0 = 400 - cruise_distance(flown(400)) / 1852
    models = [flown(R0 + offset) for offset in (-6, -2, 2, 6)]
    @test all(abs(cruise_distance(model)) <= 1 for model in models[1:2])
    burn = [model.parm[imWfuel, 2] - model.parm[imWfres, 2] for model in models]
    below, across, above = diff(burn) ./ 4 #per nmi
    @test 0.99 * min(below, above) <= across <= 1.01 * max(below, above)

    limited = off_design_model(ac, 150, 0.3)
    @test fly!(limited; max_cruise_altitude=41000 * 0.3048)
    @test cruise_distance(limited) ≈ 0 atol=1

    #mission 2 flown again after a short mission, reset as in PayloadRange
    model = flown(1000)
    PFEI = model.parm[imPFEI, 2]
    altitude, Mach = model.para[iaalt, :, 2], model.para[iaMach, :, 2]
    model.parm[imRange, 2] = 150 * 1852
    @test fly!(model)
    @test cruise_distance(model) ≈ 0 atol=1
    model.para[iaalt, ipcruise1, 2] = model.para[iaalt, ipcruise1, 1]
    model.para[iaCL, ipclimb1+1:ipdescentn-1, 2] .= model.para[iaCL, ipclimb1+1:ipdescentn-1, 1]
    model.para[iaMach, ipcruise1:ipcruisen, 2] .= model.para[iaMach, ipcruise1:ipcruisen, 1]
    model.parm[imRange, 2] = 1000 * 1852
    @test fly!(model)
    @test model.parm[imPFEI, 2] ≈ PFEI rtol=1e-7
    @test model.para[iaalt, :, 2] ≈ altitude rtol=1e-7
    @test model.para[iaMach, :, 2] ≈ Mach rtol=1e-7
end

@testset "takeoff! engine-out impossible" begin
    ac = load_default_model()
    size_aircraft!(ac; printiter=false);

    #raise rolling resistance so one-engine-out limit speed VBlim is positive but <= V2
    ac2 = deepcopy(ac)
    ac2.parg[igmuroll] = 0.1

    TASOPT.takeoff!(ac2; printTO=false)
    @test ac2.parm[imlBF, 1] ≈ 10 * ac2.parm[imlTO, 1]
    @test 0.0 < ac2.parm[imgamVTO, 1] < pi/2
    @test ac2.parm[imgamVBF, 1] == 0.0
end
