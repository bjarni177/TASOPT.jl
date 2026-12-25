using TASOPT, JLD2, TOML, CSV, Plots, Dates, SHA

struct Checkpoint
    ac::TASOPT.aircraft
    variable_names::Vector{String}
    x::Vector{Float64}          # physical units
    pfei::Float64
    feasible::Bool
    constraint_names::Vector{String}
    constraint_values::Vector{Float64}
    evaluations::Int
    settings::Dict{String, Any}
end

"""
    write_checkpoint(path, checkpoint)

Write `checkpoint` to the JLD2 file `path`, one key per field. The aircraft is stored as
"ac", so `quickload_aircraft(path)` also works.
"""
function write_checkpoint(path, checkpoint)
    # rename over the old file, so that a killed job never leaves a half-written checkpoint
    temporary = path * ".tmp"
    jldopen(temporary, "w") do file
        for field in fieldnames(Checkpoint)
            file[String(field)] = getfield(checkpoint, field)
        end
    end
    Base.Filesystem.rename(temporary, path)
end

"""
    read_checkpoint(path) -> Checkpoint
"""
function read_checkpoint(path)
    return jldopen(path, "r") do file
        Checkpoint((file[String(field)] for field in fieldnames(Checkpoint))...)
    end
end

# Case name: <datetime>_<fuel>_<pax>_<range>_<mach>_<config>, see docs/naming_scheme_v2.md
const CASE_DATETIME_FORMAT = dateformat"yyyymmdd\THHMMSS"
const FUEL_TOKENS = Dict("JetA" => "JetA", "LH2" => "LH2", "CH4" => "LCH4",
    "C2H6" => "LC2H6", "C2H4" => "LC2H4", "C2H5OH" => "EtOH")
const CRYOGENIC_FUELS = ("LH2", "CH4", "C2H6", "C2H4")
const TANK_TOKENS = Dict("front" => "fwd", "rear" => "aft", "both" => "bth")
# insulation material of all layers
const INSULATION_TOKENS = Dict("polyurethane27" => "pu27", "polyurethane32" => "pu32",
    "polyurethane35" => "pu35", "rohacell41s" => "ro41", "mylar" => "my",
    "microspheres" => "ms")
# in the order in which they appear in the name
const HEAT_EXCHANGER_TOKENS = ["PreC" => "pc", "InterC" => "ic", "Regen" => "rg",
    "TurbC" => "tc"]

# at least one heat exchanger token, or "nohx"
const HEAT_EXCHANGER_PATTERN = "(?:nohx|(?=[a-z])(?:pc)?(?:ic)?(?:rg)?(?:tc)?)"
const CASE_NAME_REGEX = Regex(string(
    "^(\\d{8}T\\d{6})",
    "_(", join(values(FUEL_TOKENS), "|"), ")",
    "_P(\\d{3})_R(\\d{4})nmi_M(\\d{3})",
    "_((?:wing|(?:", join(values(TANK_TOKENS), "|"), ")-(?:al|cf)-(?:",
    join(values(INSULATION_TOKENS), "|"), "))-", HEAT_EXCHANGER_PATTERN, ")\\z"))

function tank_wall_token(material)
    material.name == "Al-2219-T87" && return "al"
    startswith(material.name, "CFRP-IM7-8552-") && return "cf"
    error("No case name token for tank wall material \"$(material.name)\"")
end

# `<tank>[-<wall>-<insulation>]-<heat exchangers>`
function config_token(ac)
    fuel = string(Symbol(ac.options.opt_fuel))
    types = [hx.type for hx in ac.engine.heat_exchangers]
    known = first.(HEAT_EXCHANGER_TOKENS)
    for type in types
        type in known || error("No case name token for heat exchanger \"$type\"")
    end
    fuel == "JetA" && !isempty(types) && error("Jet-A with heat exchangers $types")
    hx = join(token for (type, token) in HEAT_EXCHANGER_TOKENS if type in types)
    isempty(hx) && (hx = "nohx")

    if ac.options.has_wing_fuel
        fuel in CRYOGENIC_FUELS && error("Cryogenic fuel $fuel stored in the wing")
        return "wing-$hx"
    end
    fuel == "JetA" && error("JetA stored in a fuselage tank")

    tank = ac.fuse_tank
    haskey(TANK_TOKENS, tank.placement) ||
        error("No case name token for tank placement \"$(tank.placement)\"")
    layers = [material.name for material in tank.material_insul]
    allequal(layers) && haskey(INSULATION_TOKENS, first(layers)) ||
        error("No case name token for insulation layers $layers")
    return join((TANK_TOKENS[tank.placement], tank_wall_token(tank.inner_material),
        INSULATION_TOKENS[first(layers)], hx), "-")
end

# zero-padded to the field width of the name
function name_number(value, width)
    digits = string(value)
    0 <= value && length(digits) <= width ||
        error("$value does not fit in $width digits of the case name")
    return lpad(digits, width, '0')
end

"""
    case_name(ac, start_time::DateTime) -> String

Name of the case of aircraft `ac` whose optimization started at `start_time` (UTC).
"""
function case_name(ac, start_time::DateTime)
    pax = round(Int, ac.fuselage.cabin.exit_limit)  # seats, not the design payload
    range_nmi = round(Int, ac.parm[imRange, 1] / 1852)
    mach = round(Int, 100 * ac.para[iaMach, ipcruise1, 1])
    return join((Dates.format(start_time, CASE_DATETIME_FORMAT),
        FUEL_TOKENS[string(Symbol(ac.options.opt_fuel))], "P" * name_number(pax, 3),
        "R" * name_number(range_nmi, 4) * "nmi", "M" * name_number(mach, 3),
        config_token(ac)), "_")
end

"""
    parse_case_name(name) -> (; start_time, fuel, pax, range_nmi, mach, config)

Fields of a name made by `case_name`; `fuel` and `config` are the tokens of the name.
"""
function parse_case_name(name)
    found = match(CASE_NAME_REGEX, name)
    found === nothing && error("Not a case name: \"$name\"")
    time_text, fuel, pax, range_nmi, mach, config = String.(found.captures)
    start_time = tryparse(DateTime, time_text, CASE_DATETIME_FORMAT)
    start_time === nothing && error("Invalid date in case name \"$name\"")
    return (; start_time, fuel, pax = parse(Int, pax), range_nmi = parse(Int, range_nmi),
        mach = parse(Int, mach) / 100, config)
end

# Quantities of reference/tasopt_mapping.csv that the sized aircraft holds: (name, value, unit)
function sizing_rows(ac)
    layout = ac.fuselage.layout
    radius = layout.cross_section.radius
    fuselage_length = layout.x_end - layout.x_nose
    wing, htail, vtail = ac.wing.layout, ac.htail.layout, ac.vtail.layout
    W_MTO = ac.parg[igWMTO]
    static_engine(i) = ac.pare[i, ipstatic, 1]
    return [
        ("typical 2-class seats", ac.parm[imWpay, 1] / ac.parm[imWperpax, 1], "seats"),
        ("max seats (all-economy)", ac.fuselage.cabin.exit_limit, "seats"),
        ("MTOW", W_MTO / TASOPT.gee, "kg"),
        ("landing weight, design mission",
            ac.para[iafracW, ipdescentn, 1] * W_MTO / TASOPT.gee, "kg"),
        ("MZFW", (W_MTO - ac.parg[igWfuel] - ac.parg[igWpay] + ac.parg[igWpaymax]) /
            TASOPT.gee, "kg"),
        ("OEW (manufacturer baseline)",
            (W_MTO - ac.parg[igWfuel] - ac.parg[igWpay]) / TASOPT.gee, "kg"),
        ("max structural payload", ac.parg[igWpaymax] / TASOPT.gee, "kg"),
        ("max fuel capacity (volume)",
            usable_fuel_capacity(ac) / (ac.parg[igrhofuel] * TASOPT.gee), "m3"),
        ("max fuel capacity (mass)", usable_fuel_capacity(ac) / TASOPT.gee, "kg"),
        ("overall length", fuselage_length, "m"),
        ("fuselage length", fuselage_length, "m"),
        ("fuselage max width", 2 * radius, "m"),
        ("fuselage max height",
            radius * (2 + layout.cross_section.bubble_lower_downward_shift), "m"),
        ("wingspan (no winglets)", wing.span, "m"),
        ("wing reference area", wing.S, "m2"),
        ("aspect ratio", wing.AR, "-"),
        ("quarter-chord sweep", wing.sweep, "deg"),
        ("mean aerodynamic chord", ac.wing.mean_aero_chord, "m"),
        ("horizontal tail area", htail.S, "m2"),
        ("horizontal tail span", htail.span, "m"),
        ("vertical tail area", vtail.S, "m2"),
        ("vertical tail height", vtail.span, "m"),
        ("cruise Mach (typical/LRC)", ac.para[iaMach, ipcruise1, 1], "-"),
        ("initial cruise altitude at MTOW", ac.para[iaalt, ipcruise1, 1], "m"),
        ("takeoff field length (MTOW; ISA; SL)", ac.parm[imlBF, 1], "m"),
        ("rated takeoff thrust", static_engine(ieFe) / 1000, "kN"),
        ("fan diameter", ac.parg[igdfan], "m"),
        ("bypass ratio", static_engine(ieBPR), "-"),
        # pare[ieOPR] is not updated after the last calculation of the static point
        ("overall pressure ratio", static_engine(iepilc) * static_engine(iepihc), "-"),
        ("fan pressure ratio", static_engine(iepif), "-"),
        ("HPC pressure ratio", static_engine(iepihc), "-"),
        ("LPC pressure ratio", static_engine(iepilc), "-"),
        ("engine dry weight", ac.parg[igWebare] / ac.parg[igneng] / TASOPT.gee, "kg"),
        ("nacelle length", ac.parg[iglnace], "m"),
        ("fuel, design mission", ac.parm[imWfuel, 1] / TASOPT.gee, "kg"),
        ("L/D, start of cruise", ac.para[iaCL, ipcruise1, 1] / ac.para[iaCD, ipcruise1, 1], "-"),
        # TSFC is per unit weight of fuel [1/s]
        ("TSFC, start of cruise", ac.pare[ieTSFC, ipcruise1, 1] / TASOPT.gee * 1e6, "g/(kN s)"),
    ]
end

# PFEI, or with `efficiency` PFEE [kg km per MJ of fuel, lower heating value], and fuel burned
# against range; flagged points get their own marker
function plot_offdesign(rows, figure_file; efficiency = false)
    range_nmi = [r.range_nmi for r in rows]
    flags = [
        ("Over MTOW or fuel capacity", [r.converged && !r.feasible for r in rows], :xcross, 9),
        ("No cruise segment", [r.no_cruise for r in rows], :utriangle, 7),
        ("Altitude limited", [r.altitude_limited for r in rows], :diamond, 5),
    ]
    energy = efficiency ?
        ("PFEE [kg km/MJ]", [1000 / (TASOPT.gee * r.pfei) for r in rows], :bottomright) :
        ("PFEI", [r.pfei for r in rows], :topright)
    panels = map((energy,
            ("Fuel burned [kg]", [r.fuel_burned_N / TASOPT.gee for r in rows], :topleft))) do (label, y, legend)
        panel = plot(range_nmi, y; xlabel = "Range [nmi]", ylabel = label, label = "Mission",
            marker = :circle, markersize = 3, legend, yformatter = :plain)
        for (flag_label, flagged, shape, size) in flags
            any(flagged) && scatter!(panel, range_nmi[flagged], y[flagged];
                label = flag_label, markershape = shape, markersize = size)
        end
        panel
    end
    savefig(plot(panels...; layout = (2, 1), size = (700, 700), left_margin = 5Plots.mm),
        figure_file)
end

# Commit and state of the tracked files of this source folder
function git_state()
    try
        git(args...) = readchomp(Cmd(["git", "-C", @__DIR__, args...]))
        return git("rev-parse", "HEAD"),
            !isempty(git("status", "--porcelain", "--untracked-files=no"))
    catch e
        e isa InterruptException && rethrow()
        @warn "git is not available" exception = e
        return "unknown", true
    end
end

# within 1 % of the limit or beyond
constraint_is_active(violation) = violation >= -0.01

"""
    save_case(case_dir, problem, result, offdesign_rows; baseline_toml, constraints_toml,
        start_time, wall_time_s, settings, start_file = nothing, figures = true,
        ceiling = 12496.8)

Write the finished optimization `result` to the existing folder `case_dir`: the aircraft,
figures, tables and, last, `metadata.toml`, whose presence marks a complete case.
`offdesign_rows` is the output of `offdesign_sweep`, `settings` the optimizer settings.
`figures = false` writes no figures. `ceiling` [m] is the highest cruise altitude of the
payload-range missions.
"""
function save_case(case_dir, problem, result, offdesign_rows; baseline_toml,
        constraints_toml, start_time, wall_time_s, settings, start_file = nothing,
        figures = true, ceiling = 12496.8)
    result.model === nothing && error("No converged design to save")
    ac = deepcopy(result.model)
    file(name) = joinpath(case_dir, name)
    name = case_name(ac, start_time)

    quicksave_aircraft(ac, file("aircraft.jld2"))
    CSV.write(file("offdesign.csv"), offdesign_rows)
    if figures
        plot_history(file("history.csv"), file("history.png"))
        plot_offdesign(offdesign_rows, file("offdesign.png"))
        plot_offdesign(offdesign_rows, file("offdesign_pfee.png"); efficiency = true)
        # PayloadRange shares data with the model it is given
        PayloadRange(deepcopy(ac); filename = file("payload_range.png"), printTO = false,
            max_cruise_altitude = ceiling)
        savefig(stickfig(ac), file("stickfig_top.png"))
        savefig(TASOPT.side_view(ac), file("stickfig_side.png"))
        savefig(TASOPT.front_view(ac), file("stickfig_front.png"))
    end
    open(file("sizing.txt"), "w") do io
        TASOPT.weight_buildup(ac; io)
        TASOPT.geometry(ac; io)
        TASOPT.aero(ac; io)
    end
    rows = sizing_rows(ac)
    CSV.write(file("sizing.csv"),
        (quantity = first.(rows), value = getindex.(rows, 2), unit = last.(rows)))

    limits = Dict(spec["name"] => spec
        for spec in TOML.parsefile(constraints_toml)["constraint"])
    git_commit, git_dirty = git_state()
    payload_pax = ac.parm[imWpay, 1] / ac.parm[imWperpax, 1]
    best = result.best
    metadata = Dict(
        "case_name" => name,
        "start_time" => start_time,
        "wall_time_s" => wall_time_s,
        "git_commit" => git_commit,
        "git_dirty" => git_dirty,
        "baseline_toml" => baseline_toml,
        "baseline_sha256" => bytes2hex(sha256(read(baseline_toml))),
        "start_file" => something(start_file, ""),
        "design_range_nmi" => ac.parm[imRange, 1] / 1852,
        "design_mach" => ac.para[iaMach, ipcruise1, 1],
        "payload_pax" => payload_pax,
        "payload_N" => ac.parm[imWpay, 1],
        "exit_limit" => ac.fuselage.cabin.exit_limit,
        "load_factor" => payload_pax / ac.fuselage.cabin.exit_limit,
        # of the burned fuel of the design mission
        "reserve_fraction" => ac.parm[imWfres, 1] / (ac.parm[imWfuel, 1] - ac.parm[imWfres, 1]),
        "result" => Dict(
            "feasible" => best.feasible,
            "pfei" => best.pfei,
            "return_code" => String(result.return_code),
            "evaluations" => result.evaluations,
            "failed_evaluations" => count(e -> e.status != :ok, result.history)),
        "optimizer" => merge(settings, Dict("design_iter" => problem.design_iter)),
        "design_variable" => [Dict("name" => v.name, "value" => value, "lower" => v.lower,
                "upper" => v.upper, "initial_step" => v.initial_step)
            for (v, value) in zip(problem.design_variables, best.x)],
        "constraint" => [Dict("name" => c.name, "kind" => limits[c.name]["kind"],
                "limit" => limits[c.name]["limit"], "unit" => limits[c.name]["unit"],
                "violation" => g, "tolerance" => c.tolerance,
                "active" => constraint_is_active(g))
            for (c, g) in zip(problem.constraints, best.constraint_values)],
    )
    # written last and renamed into place
    temporary = file("metadata.toml.tmp")
    open(io -> TOML.print(io, metadata), temporary, "w")
    Base.Filesystem.rename(temporary, file("metadata.toml"))
end
