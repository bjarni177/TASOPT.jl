using TASOPT

isdefined(Main, :igAR) || include(TASOPT.__TASOPTindices__)

# Copy of `ac` with mission 2 a full copy of mission 1; nothing is shared with `ac`
function copy_with_second_mission(ac)
    model = deepcopy(ac)
    model.parm = repeat(model.parm[:, 1:1], 1, 2)
    model.para = repeat(model.para[:, :, 1:1], 1, 1, 2)
    model.pare = repeat(model.pare[:, :, 1:1], 1, 1, 2)
    for hx in model.engine.heat_exchangers
        hx.HXgas_mission = hcat(hx.HXgas_mission[:, 1], deepcopy(hx.HXgas_mission[:, 1]))
    end
    # per-mission tank temperature; empty without a fuselage tank
    TSLtank = model.fuse_tank.TSLtank
    isempty(TSLtank) || (model.fuse_tank.TSLtank = [TSLtank[1], TSLtank[1]])
    return model
end

"""
    offdesign_sweep(ac; step_nmi = 250, ceiling = 12496.8, payload_N = design payload)

Fly the sized aircraft `ac` with `payload_N` over multiples of `step_nmi` below the design
range, then at the design range. Returns one `NamedTuple` per range (SI units unless named
otherwise). The cruise CL is lowered where needed to stay at or below `ceiling` [m]
(`altitude_limited`). Where climb and descent fill the whole range, the top of climb is lower
and there is no cruise segment (`no_cruise`). `ac` is not modified.
"""
function offdesign_sweep(ac; step_nmi = 250, ceiling = 12496.8,
        payload_N = ac.parm[imWpay, 1])
    design_range = ac.parm[imRange, 1]
    # a step that reaches the design range up to round-off must not repeat it
    ranges = [nmi * 1852 for nmi in step_nmi:step_nmi:design_range/1852]
    filter!(r -> r < design_range && !isapprox(r, design_range), ranges)
    push!(ranges, design_range)

    return map(ranges) do range_m
        model = copy_with_second_mission(ac)
        model.parm[imRange, 2] = range_m
        model.parm[imWpay, 2] = payload_N
        converged = false
        message = ""
        try
            converged = fly_mission!(model, 2; opt_prescribed_cruise_parameter = "CL", printTO = false,
                max_cruise_altitude = ceiling)
            converged || (message = "mission did not converge")
        catch e
            e isa Union{ErrorException, DomainError, ArgumentError} || rethrow()
            message = "$(nameof(typeof(e))): $(first(split(sprint(showerror, e), '\n')))"
        end

        parm = view(model.parm, :, 2)
        para = view(model.para, :, :, 2)
        pare = view(model.pare, :, :, 2)
        # results of an unconverged mission are meaningless
        result(value) = converged ? value : NaN
        fuel_N = result(parm[imWfuel])
        reserve_N = result(parm[imWfres])
        WTO_N = result(parm[imWTO])
        cruise_distance_m = result(para[iaRange, ipcruisen] - para[iaRange, ipcruise1])
        max_altitude_m = result(maximum(view(para, iaalt, :)))
        no_cruise = cruise_distance_m <= 1

        (
            range_nmi = range_m / 1852,
            range_m = range_m,
            payload_N = parm[imWpay],
            pfei = result(parm[imPFEI]),
            fuel_burned_N = fuel_N - reserve_N,  # includes vented fuel, as PFEI does
            fuel_N = fuel_N,
            reserve_N = reserve_N,
            WTO_N = WTO_N,
            cruise_altitude_m = result(para[iaalt, ipcruise1]),
            cruise_CL = result(para[iaCL, ipcruise1]),
            cruise_distance_m = cruise_distance_m,
            max_altitude_m = max_altitude_m,
            climb_rate_m_s = result(para[iagamV, ipclimbn] * pare[ieu0, ipclimbn]),
            # comparisons with NaN are false, so the flags are false if not converged
            feasible = WTO_N <= model.parg[igWMTO] + 1.0 &&
                fuel_N <= usable_fuel_capacity(model) + 1.0,
            converged = converged,
            no_cruise = no_cruise,
            # the top of climb of a short mission is below the ceiling
            altitude_limited = !no_cruise && result(para[iaCL, ipcruise1]) <
                ac.para[iaCL, ipcruise1, 1] * (1 - 1e-6),
            message = message,
        )
    end
end
