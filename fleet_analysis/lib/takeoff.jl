using TASOPT

isdefined(Main, :igAR) || include(TASOPT.__TASOPTindices__)

"""
    hot_day_takeoff(ac, air_temperature) -> (; field_length, climb_gradient)

Takeoff of the sized aircraft `ac` at the takeoff weight of its design mission, at sea level
and `air_temperature` [K], with the takeoff Tt4 of the design (no flat rating).
`field_length` [m] is the balanced field length, `climb_gradient` [-] that of the second
segment: one engine out, gear up, at V2. Both can be NaN if the engine does not converge,
`field_length` also if the field-length iteration does not. `ac` is not modified.
"""
function hot_day_takeoff(ac, air_temperature)
    # `takeoff!` alone would use the stored engine and air states, and clips the gradient at 1 %
    model = deepcopy(ac)
    parm = view(model.parm, :, 1)
    para = view(model.para, :, :, 1)
    pare = view(model.pare, :, :, 1)
    parg, S = model.parg, model.wing.layout.S

    air = TASOPT.atmos(0.0, air_temperature - TASOPT.atmos(0.0).T)
    for ip in (ipstatic, iprotate, iptakeoff)
        # same lift coefficient at the speeds as on the design day
        ip == ipstatic || (pare[ieu0, ip] *= sqrt(pare[ierho0, ip] / air.ρ))
        pare[iep0, ip], pare[ieT0, ip], pare[iea0, ip] = air.p, air.T, air.a
        pare[ierho0, ip], pare[iemu0, ip] = air.ρ, air.μ
        pare[ieM0, ip] = para[iaMach, ip] = pare[ieu0, ip] / air.a
        para[iaReunit, ip] = pare[ieu0, ip] * air.ρ / air.μ
    end
    for ip in (ipstatic, iprotate)
        model.engine.enginecalc!(model, "off_design", 1, ip, false)
        pare[ieConvFail, ip] == 0 || return (field_length = NaN, climb_gradient = NaN)
    end
    parm[imlBF] = NaN  # `takeoff!` leaves it unchanged if its iteration does not converge
    TASOPT.takeoff!(model; printTO = false)

    # thrust curve and dead-engine drag of `takeoff!`, at V2 with the gear up
    F_static, F_rotate = pare[ieFe, ipstatic], pare[ieFe, iprotate]
    V_rotate, V2 = pare[ieu0, iprotate], pare[ieu0, iptakeoff]
    thrust = (parg[igneng] - 1) *
        ((F_static + F_rotate) / 2 - (F_static - F_rotate) * (V2 / V_rotate)^2 / 2)
    CD_engine = parg[igcdefan] * 0.25 * pi * parg[igdfan]^2 / S
    drag = 0.5 * air.ρ * V2^2 * S * (para[iaCD, ipclimb1] + CD_engine)
    return (field_length = parm[imlBF], climb_gradient = (thrust - drag) / parm[imWTO])
end
