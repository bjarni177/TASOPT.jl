# Fuel reserves: fraction of the trip fuel, or contingency + diversion + hold
using TOML

default_toml = joinpath(TASOPT.__TASOPTroot__, "../example/defaults/default_input.toml")
reserve_mode = "contingency_diversion_hold"

# Inputs in SI units. reserve_keys writes them to a TOML, expected_reserve applies them
reserve_inputs = (contingency = 0.05, t_long = 3 * 3600.0, R_div = (100 * 1852.0, 200 * 1852.0),
    t_hold = (45 * 60.0, 30 * 60.0), V_EAS = 230 * 1852 / 3600, h_hold = 10000 * 0.3048)

reserve_keys(i) = Dict("fuel_reserve_mode" => reserve_mode, "reserve_contingency" => i.contingency,
    "reserve_long_flight_time" => "$(i.t_long) s",
    "reserve_diversion_range" => ["$(R) m" for R in i.R_div],
    "reserve_hold_time" => ["$(t) s" for t in i.t_hold],
    "reserve_hold_KIAS" => "$(i.V_EAS) m/s",
    "reserve_hold_alt" => "$(i.h_hold) m")

# Model read from a copy of `base` with `mission` merged into its [Mission] table
function read_with_mission(mission; base = default_toml, range_nmi = nothing)
    data = TOML.parsefile(base)
    merge!(data["Mission"], mission)
    range_nmi === nothing || (data["Mission"]["range"] = "$range_nmi nmi")
    path = joinpath(mktempdir(), "input.toml")
    open(io -> TOML.print(io, data), path, "w")
    return read_aircraft_model(path)
end

function size_with_mission(mission; kwargs...)
    ac = read_with_mission(mission; kwargs...)
    @test size_aircraft!(ac; iter = 50, printiter = false)
    return ac
end

trip_fuel(ac, im) = ac.parg[igWMTO] * (ac.para[iafracW, ipclimb1, im] -
    ac.para[iafracW, ipdescentn, im]) + ac.parm[imWfvent, im]

is_long_flight(ac, im, i) = ac.parm[imRange, im] / ac.pare[ieu0, ipcruise1, im] > i.t_long

# Diversion and hold of mission `im`, recomputed from the final state. The TSFC of the hold is that
# of the engine calculation at `iptest`
function expected_diversion_and_hold(ac, im, i)
    W_land = ac.parg[igWMTO] * ac.para[iafracW, ipdescentn, im]
    k = is_long_flight(ac, im, i) ? 2 : 1
    CL, CD, CDi = (ac.para[j, ipcruisen, im] for j in (iaCL, iaCD, iaCDi))
    x_div = i.R_div[k] * ac.pare[ieTSFC, ipcruisen, im] / (ac.pare[ieu0, ipcruisen, im] * CL / CD)
    CL_hold = 2 * W_land / (TASOPT.atmos(0.0).ρ * i.V_EAS^2 * ac.wing.layout.S)
    LoD_hold = CL_hold / (CD - CDi + CDi / CL^2 * CL_hold^2)
    x_hold = i.t_hold[k] * ac.pare[ieTSFC, iptest, im] / LoD_hold
    thrust = W_land * exp(-x_div) / LoD_hold / ac.parg[igneng]  # per engine
    return (; W_land, x_div, x_hold, thrust)
end

# Reserve fuel weight [N] of mission `im`
function expected_reserve(ac, im, i)
    hold = expected_diversion_and_hold(ac, im, i)
    return i.contingency * trip_fuel(ac, im) + hold.W_land * (1 - exp(-(hold.x_div + hold.x_hold)))
end

# The engine at `iptest` is converged at the holding condition of mission `im`
function expect_hold_engine_point(ac, im, i)
    atmosphere = TASOPT.atmos(i.h_hold, ac.parm[imDeltaTatm, im])
    V = i.V_EAS * sqrt(TASOPT.atmos(0.0).ρ / atmosphere.ρ)
    @test ac.pare[ieConvFail, iptest, im] == 0
    @test ac.para[iaalt, iptest, im] ≈ i.h_hold
    @test ac.pare[iep0, iptest, im] ≈ atmosphere.p
    @test ac.pare[ieu0, iptest, im] ≈ V
    @test ac.pare[ieM0, iptest, im] ≈ V / atmosphere.a
    @test ac.pare[ieFe, iptest, im] ≈ expected_diversion_and_hold(ac, im, i).thrust rtol = 1e-5
end

function expect_reserve_and_weight_closure(ac, im, i)
    Wres = ac.parm[imWfres, im]
    expect_hold_engine_point(ac, im, i)
    @test Wres ≈ expected_reserve(ac, im, i) rtol = 1e-6
    @test ac.parm[imWfuel, im] ≈ trip_fuel(ac, im) + Wres rtol = 1e-6
    # landing weight = takeoff weight - trip fuel = empty + payload + reserves (+ vented fuel, which
    # the flight profile does not remove)
    W_land = ac.parg[igWMTO] * ac.para[iafracW, ipdescentn, im]
    W_zero_fuel = ac.parg[igWMTO] - ac.parg[igWfuel] - ac.parg[igWpay] + ac.parm[imWpay, im]
    @test W_land ≈ ac.parm[imWTO, im] - (trip_fuel(ac, im) - ac.parm[imWfvent, im]) rtol = 1e-6
    @test W_land ≈ W_zero_fuel + Wres + ac.parm[imWfvent, im] rtol = 1e-6
end

# Fly a copy of the sized `ac` at `range_nmi` as mission 2
function fly_offdesign(ac, range_nmi; kwargs...)
    model = deepcopy(ac)
    model.parm = repeat(model.parm[:, 1:1], 1, 2)
    model.para = repeat(model.para[:, :, 1:1], 1, 1, 2)
    model.pare = repeat(model.pare[:, :, 1:1], 1, 1, 2)
    model.parm[imRange, 2] = range_nmi * 1852
    @test fly_mission!(model, 2; printTO = false, kwargs...)
    return model
end

@testset "fraction fuel reserves" begin
    ac = load_default_model()
    @test size_aircraft!(ac; printiter = false)
    # values of the default model before the reserve modes were introduced
    @test ac.parm[imPFEI, 1] ≈ 0.9402313710034373 rtol = 1e-12
    @test ac.parg[igWMTO] ≈ 878255.298680392 rtol = 1e-12

    # an explicit "fraction" is the same as no mode; the keys of the other mode are not read
    explicit = read_with_mission(Dict("fuel_reserve_mode" => "fraction"))
    @test size_aircraft!(explicit; printiter = false)
    @test explicit.parm[imPFEI, 1] == ac.parm[imPFEI, 1]
    @test explicit.parg[igWMTO] == ac.parg[igWMTO]

    @test ac.parm[imWfres, 1] ≈ 0.2 * trip_fuel(ac, 1) rtol = 1e-8
    # no holding engine calculation
    @test ac.pare[ieu0, iptest, 1] == 0 && ac.pare[ieTSFC, iptest, 1] == 0
    short = fly_offdesign(ac, 1000)
    @test short.parm[imWfres, 2] ≈ 0.2 * trip_fuel(short, 2) rtol = 1e-8
end

@testset "contingency, diversion and hold reserves" begin
    designs = Dict(range => size_with_mission(reserve_keys(reserve_inputs); range_nmi = range)
        for range in (1000, 3000))
    for (range, ac) in designs
        @test ac.parg[igfreserve] == -1
        @test is_long_flight(ac, 1, reserve_inputs) == (range == 3000)
        expect_reserve_and_weight_closure(ac, 1, reserve_inputs)
    end

    # an off-design mission has its own reserve, a larger part of its trip fuel
    design = designs[3000]
    short = fly_offdesign(design, 800)
    expect_reserve_and_weight_closure(short, 2, reserve_inputs)
    @test short.parm[imWfres, 2] / trip_fuel(short, 2) > design.parm[imWfres, 1] / trip_fuel(design, 1)

    # all inputs changed
    other = (contingency = 0.1, t_long = 7 * 3600.0, R_div = (150 * 1852.0, 300 * 1852.0),
        t_hold = (60 * 60.0, 20 * 60.0), V_EAS = 130.0, h_hold = 1500.0)
    ac = size_with_mission(reserve_keys(other))
    @test !is_long_flight(ac, 1, other)
    expect_reserve_and_weight_closure(ac, 1, other)

    # the holding altitude acts through the engine
    high = size_with_mission(reserve_keys(merge(reserve_inputs, (h_hold = 6000.0,))))
    @test !isapprox(high.pare[ieTSFC, iptest, 1], design.pare[ieTSFC, iptest, 1]; rtol = 1e-3)
    @test !isapprox(high.parm[imWfres, 1], design.parm[imWfres, 1]; rtol = 1e-4)

    # the initial engine guess does not change the reserve
    reserves = map((true, false)) do initializes_engine
        flown = deepcopy(design)
        @test fly_mission!(flown, 1; initializes_engine, printTO = false)
        flown.parm[imWfres, 1]
    end
    @test reserves[1] ≈ reserves[2] rtol = 1e-6
    @test reserves[1] ≈ design.parm[imWfres, 1] rtol = 1e-6

    # no contingency, diversion or hold: no reserves
    none = merge(reserve_inputs, (contingency = 0.0, R_div = (0.0, 0.0), t_hold = (0.0, 0.0)))
    ac = size_with_mission(reserve_keys(none))
    @test ac.parm[imWfres, 1] == 0
    zero_fraction = size_with_mission(Dict("fuel_reserves" => 0.0))
    @test ac.parm[imPFEI, 1] ≈ zero_fraction.parm[imPFEI, 1] rtol = 1e-6
end

@testset "fuel reserves near the long-flight time" begin
    ac = size_with_mission(reserve_keys(reserve_inputs))
    # range flown in the long-flight time at the design cruise speed, about 1380 nmi
    limit_nmi = reserve_inputs.t_long * ac.pare[ieu0, ipcruise1, 1] / 1852

    for (factor, long) in ((0.998, false), (1.002, true))
        design = size_with_mission(reserve_keys(reserve_inputs); range_nmi = factor * limit_nmi)
        @test is_long_flight(design, 1, reserve_inputs) == long
        expect_reserve_and_weight_closure(design, 1, reserve_inputs)
    end
    size_with_mission(reserve_keys(reserve_inputs); range_nmi = limit_nmi)

    # fly_offdesign tests the convergence of each mission
    for range in 1340:5:1420, parameter in ("CL", "altitude")
        fly_offdesign(ac, range; opt_prescribed_cruise_parameter = parameter)
    end
end

@testset "fuel reserve input" begin
    # other units than in reserve_keys
    ac = read_with_mission(merge(reserve_keys(reserve_inputs), Dict(
        "reserve_long_flight_time" => "180 min",
        "reserve_diversion_range" => ["185.2 km", "200 nmi"],
        "reserve_hold_time" => ["0.75 hr", "30 min"],
        "reserve_hold_KIAS" => "230 kts",
        "reserve_hold_alt" => "3.048 km")))
    input_rows = [imfcont, imtlongflight, imRdiv1, imRdiv2, imThold1, imThold2, imVhold, imhhold]
    i = reserve_inputs
    @test ac.parm[input_rows, 1] ≈ [i.contingency, i.t_long, i.R_div..., i.t_hold..., i.V_EAS, i.h_hold] rtol = 1e-4
    @test ac.parg[igfreserve] == -1

    path = joinpath(mktempdir(), "saved.toml")
    save_aircraft_model(ac, path)
    saved = read_aircraft_model(path)
    @test saved.parg[igfreserve] == -1
    @test saved.parm[input_rows, 1] ≈ ac.parm[input_rows, 1]

    err = try
        read_with_mission(Dict("fuel_reserve_mode" => "banana"))
    catch e
        e
    end
    @test err isa Exception && occursin("banana", sprint(showerror, err))
end

@testset "liquid hydrogen with contingency, diversion and hold reserves" begin
    cryo_toml = joinpath(TASOPT.__TASOPTroot__, "../example/cryo_input.toml")
    ac = size_with_mission(reserve_keys(reserve_inputs); base = cryo_toml)
    expect_reserve_and_weight_closure(ac, 1, reserve_inputs)
end
