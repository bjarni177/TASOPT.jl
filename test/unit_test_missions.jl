@testset "mission" verbose=true begin

    ac = load_default_model()
    size_aircraft!(ac; printiter=false);

    #a. verify that fly_mission!() produces same results as size_aircraft!() call
    pfei_sizecall = ac.parm[imPFEI, 1]

    fly_mission!(ac, 1; printTO=false)
    pfei_missioncall = ac.parm[imPFEI, 1]
    @test pfei_sizecall ≈ pfei_missioncall
        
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
