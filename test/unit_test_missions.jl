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
