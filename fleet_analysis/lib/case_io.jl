using TASOPT, JLD2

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
