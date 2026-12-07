# Wire protocol of the QuantumX server (DAQQuantumX.Server) and its client (DAQQuantumXClient).
# This file is identical in both packages: change both together and raise PROTOCOL_VERSION
# when the format or the operations change.
#
# Frames: UInt64 payload length, then the payload: one value in the encoding below
# (little endian, as on all x86/x64/ARM machines this runs on).
#   request:  (op::Symbol, args::Tuple, kwargs::NamedTuple)
#   (values: nothing, Bool, Int64, UInt64, Float64, Float32, String, Symbol, Pair, DateTime,
#    Tuple, NamedTuple, Dict{String,Any}, Vector, Vector/Matrix{Float32}, Vector{Float64/Int64})
#   response: (:ok, value, logs) or (:error, message::String, logs)
#             logs: Vector of (level::Int64, message::String) logged on the server
# The first request is (:hello, (PROTOCOL_VERSION, token), (;)).
#
# Only plain data is encoded (no Julia type information, no code), so receiving is safe.

const PROTOCOL_VERSION = 2        # 2: Dict{String,Any} (channel_info)
const MAX_FRAME = Int64(typemax(Int32))   # bytes; larger frames are refused (also on 32 bit)

ENDIAN_BOM == 0x04030201 || error("the QuantumX protocol needs a little-endian machine")

const T_NOTHING, T_FALSE, T_TRUE, T_INT, T_FLOAT64, T_FLOAT32, T_STRING, T_SYMBOL, T_UINT64,
      T_TUPLE, T_VECTOR, T_VFLOAT32, T_VFLOAT64, T_VINT, T_MFLOAT32, T_NAMEDTUPLE, T_PAIR,
      T_DATETIME, T_DICT = 0x00:0x12

_wstring(io, s) = (b = codeunits(s); write(io, Int64(length(b)), b))
_rstring(io) = String(read(io, _rlen(io)))
function _rlen(io)
    n = read(io, Int64)
    0 <= n <= MAX_FRAME || error("protocol error: length $n")
    return Int(n)
end

encode(io::IO, ::Nothing) = write(io, T_NOTHING)
encode(io::IO, x::Bool) = write(io, x ? T_TRUE : T_FALSE)
encode(io::IO, x::UInt64) = write(io, T_UINT64, x)
function encode(io::IO, x::Integer)
    typemin(Int64) <= x <= typemax(Int64) || throw(ArgumentError("integer $x too large to send"))
    write(io, T_INT, Int64(x))
end
encode(io::IO, x::Float32) = write(io, T_FLOAT32, x)
encode(io::IO, x::Real) = write(io, T_FLOAT64, Float64(x))
encode(io::IO, x::AbstractString) = (write(io, T_STRING); _wstring(io, String(x)))
encode(io::IO, x::Symbol) = (write(io, T_SYMBOL); _wstring(io, String(x)))
encode(io::IO, x::Pair) = (write(io, T_PAIR); encode(io, x.first); encode(io, x.second))
encode(io::IO, x::DateTime) = write(io, T_DATETIME, Int64(Dates.value(x)))
function encode(io::IO, x::Tuple)
    write(io, T_TUPLE, Int64(length(x)))
    foreach(v -> encode(io, v), x)
end
function encode(io::IO, x::NamedTuple)
    write(io, T_NAMEDTUPLE, Int64(length(x)))
    foreach(k -> _wstring(io, String(k)), keys(x))
    foreach(v -> encode(io, v), values(x))
end
function encode(io::IO, x::AbstractDict{<:AbstractString})
    write(io, T_DICT, Int64(length(x)))
    for (k, v) in x
        _wstring(io, String(k)); encode(io, v)
    end
end
encode(io::IO, x::AbstractVector{Float32}) = (write(io, T_VFLOAT32, Int64(length(x))); write(io, collect(x)))
encode(io::IO, x::AbstractVector{Float64}) = (write(io, T_VFLOAT64, Int64(length(x))); write(io, collect(x)))
encode(io::IO, x::AbstractVector{<:Union{Int8,Int16,Int32,Int64,UInt8,UInt16,UInt32}}) =
    (write(io, T_VINT, Int64(length(x))); write(io, Int64.(x)))
function encode(io::IO, x::AbstractVector)
    write(io, T_VECTOR, Int64(length(x)))
    foreach(v -> encode(io, v), x)
end
encode(io::IO, x::AbstractMatrix{Float32}) =
    (write(io, T_MFLOAT32, Int64(size(x, 1)), Int64(size(x, 2))); write(io, Matrix(x)))
encode(io::IO, x) = throw(ArgumentError("cannot send a value of type $(typeof(x))"))

function decode(io::IO)
    t = read(io, UInt8)
    t == T_NOTHING && return nothing
    t == T_FALSE && return false
    t == T_TRUE && return true
    t == T_INT && return read(io, Int64)
    t == T_UINT64 && return read(io, UInt64)
    t == T_FLOAT64 && return read(io, Float64)
    t == T_FLOAT32 && return read(io, Float32)
    t == T_STRING && return _rstring(io)
    t == T_SYMBOL && return Symbol(_rstring(io))
    t == T_PAIR && return decode(io) => decode(io)
    t == T_DATETIME && return DateTime(Dates.UTM(read(io, Int64)))
    t == T_TUPLE && return Tuple(decode(io) for _ in 1:_rlen(io))
    if t == T_NAMEDTUPLE
        n = _rlen(io)
        ks = Tuple(Symbol(_rstring(io)) for _ in 1:n)
        return NamedTuple{ks}(Tuple(decode(io) for _ in 1:n))
    end
    if t == T_DICT
        d = Dict{String,Any}()
        for _ in 1:_rlen(io)
            k = _rstring(io); d[k] = decode(io)
        end
        return d
    end
    t == T_VFLOAT32 && return read!(io, Vector{Float32}(undef, _rlen(io)))
    t == T_VFLOAT64 && return read!(io, Vector{Float64}(undef, _rlen(io)))
    t == T_VINT && return read!(io, Vector{Int64}(undef, _rlen(io)))
    if t == T_MFLOAT32
        m = _rlen(io)
        return read!(io, Matrix{Float32}(undef, m, _rlen(io)))
    end
    if t == T_VECTOR
        v = Any[decode(io) for _ in 1:_rlen(io)]
        return isempty(v) ? v : [x for x in v]          # narrow the element type
    end
    error("protocol error: unknown tag $t")
end

"Send one value as a frame."
function writemsg(sock::IO, x)
    buf = IOBuffer()
    encode(buf, x)
    data = take!(buf)
    write(sock, UInt64(length(data)), data)
    flush(sock)
    return nothing
end

"Receive one frame and decode it."
function readmsg(sock::IO)
    n = read(sock, UInt64)
    n <= MAX_FRAME || error("protocol error: frame of $n bytes")
    data = read(sock, Int(n))
    length(data) == n || throw(EOFError())
    io = IOBuffer(data)
    x = decode(io)
    eof(io) || error("protocol error: trailing bytes")
    return x
end
