"""
    DAQQuantumX.Server

TCP server that makes [`DaqQuantumX`](@ref) usable from other processes: from 64-bit Julia
(which cannot load the 32-bit HBM DLL) or from other computers, with the client package
DAQQuantumXClient.jl. Run it in 32-bit Julia:

```
julia +release~x86 --project=path/to/DAQQuantumX.jl -m DAQQuantumX.Server [--port 5600]
quantumx-server [--port 5600]          # as an app (pkg> app add path/to/DAQQuantumX.jl)
```

or from a session with [`serve`](@ref). Each connection is a session with its own
`DaqQuantumX`; a module can be used by one session at a time. When a client disconnects, its
acquisition is stopped and its modules are disconnected. Warnings logged while a request (or
an acquisition started by it) runs are sent to the client.

By default only local clients can connect (`127.0.0.1`). With `--host 0.0.0.0` other computers
can connect too: give a token (`--token`, or the environment variable `QUANTUMX_SERVER_TOKEN`)
that clients must present. The connection is not encrypted.
"""
module Server

using Sockets, Dates, Logging
using DAQCore
import QuantumX
import ..DAQQuantumX
import ..DAQQuantumX: DaqQuantumX, set_filter, set_sensor, set_zero, set_led_mode, flash_led,
                      sync_status, analog_connectors

include("protocol.jl")

export serve, DEFAULT_PORT

const DEFAULT_PORT = 5600
const MAX_LOGS = 1000                # log messages kept per session between requests

mutable struct Session
    id::Int
    peer::String
    dev::Union{DaqQuantumX,Nothing}
    logs::Vector{Tuple{Int64,String}}
end

const INUSE = Dict{String,Int}()     # module ip => session id
const SESSIONS = Dict{Int,Session}()
const NEXT_ID = Ref(0)

# ------------------------------------------------------------------ logging

# Flushes after each message, so that a redirected server log is written at once.
struct FlushLogger <: AbstractLogger
    parent::AbstractLogger
end
Logging.min_enabled_level(l::FlushLogger) = Logging.min_enabled_level(l.parent)
Logging.shouldlog(l::FlushLogger, args...) = Logging.shouldlog(l.parent, args...)
Logging.catch_exceptions(l::FlushLogger) = Logging.catch_exceptions(l.parent)
function Logging.handle_message(l::FlushLogger, args...; kwargs...)
    Logging.handle_message(l.parent, args...; kwargs...)
    flush(stderr); flush(stdout)
end

# Passes messages to the server's logger and keeps warnings and errors for the client (sent
# with the next response). Tasks started during a request (the acquisition) inherit it.
struct ForwardLogger <: AbstractLogger
    session::Session
    parent::AbstractLogger
end
Logging.min_enabled_level(::ForwardLogger) = Logging.Info
Logging.shouldlog(::ForwardLogger, args...) = true
Logging.catch_exceptions(::ForwardLogger) = true

_excstring(v) = v isa Tuple && !isempty(v) && v[1] isa Exception ? sprint(showerror, v[1]) :
                v isa Exception ? sprint(showerror, v) : repr(v)

function Logging.handle_message(l::ForwardLogger, level, message, _module, group, id, file, line; kwargs...)
    msg = string(message)
    for (k, v) in kwargs
        k === :maxlog && continue
        msg *= "\n  " * string(k) * " = " * (k === :exception ? _excstring(v) : repr(v))
    end
    logs = l.session.logs
    level >= Logging.Warn && length(logs) < MAX_LOGS && push!(logs, (Int64(level.level), msg))
    Logging.handle_message(l.parent, level, "[session $(l.session.id)] " * string(message),
                           _module, group, id, file, line; kwargs...)
end

_drain(s::Session) = (v = copy(s.logs); empty!(s.logs); v)

# ------------------------------------------------------------------ plain values

# Values the client can receive: QuantumX structs become named tuples, enums symbols,
# C strings strings.
_plain(x::Union{Nothing,Bool,Number,String,Symbol,DateTime}) = x
_plain(x::Enum) = x in instances(typeof(x)) ? Symbol(x) : Int64(Integer(x))   # (zeroed structs)
_plain(x::AbstractString) = String(x)
_plain(x::Tuple{}) = ()
_plain(x::NTuple{N,UInt8}) where {N} = QuantumX.cstring(x)
_plain(x::Tuple) = map(_plain, x)
_plain(x::Pair) = _plain(x.first) => _plain(x.second)
_plain(x::NamedTuple) = map(_plain, x)
_plain(x::AbstractArray{<:Union{Float32,Float64,Int64,Int32}}) = x
_plain(x::AbstractVector) = map(_plain, x)
_plain(x::AbstractDict) = Dict{String,Any}(string(k) => _plain(v) for (k, v) in x)
function _plain(X::MeasData)
    s = X.sampling
    return (devname = X.devname, devtype = X.devtype, rate = s.rate, nsamples = s.nsamples,
            time = s.time, data = X.data, names = collect(daqchannels(X.chans)),
            physchans = collect(X.chans.physchans), units = X.units)
end
function _plain(x)
    T = typeof(x)
    isstructtype(T) || throw(ArgumentError("cannot send a value of type $T"))
    return NamedTuple{fieldnames(T)}(map(f -> _plain(getfield(x, f)), fieldnames(T)))
end

# ------------------------------------------------------------------ operations

function _info(dev::DaqQuantumX)
    c = dev.config
    conf = fhaskey(c, "rate") ? (rate = fparam(c, "rate"), time = fparam(c, "time"),
                                 nsamples = iparam(c, "nsamples")) : nothing
    return (name = dev.name, devtype = dev.devtype,
            modules = [(ip = d.ip, master = k == dev.master) for (k, d) in enumerate(dev.devices)],
            channels = collect(daqchannels(dev)), units = copy(dev.units),
            physchans = collect(dev.chans.physchans), config = conf, reading = isreading(dev))
end

# operations on the session's device: op => function(dev, args...; kw...)
const DEVOPS = Dict{Symbol,Function}(
    :daqaddinput => daqaddinput,
    :daqconfigdev => daqconfigdev,
    :daqconfig => daqconfig,
    :daqstart => (dev) -> (daqstart(dev); nothing),
    :daqstop => daqstop,
    :daqread => daqread,
    :daqacquire => daqacquire,
    :daqpeek => daqpeek,
    :isreading => isreading,
    :samplesread => samplesread,
    :set_filter => set_filter,
    :set_sensor => set_sensor,
    :set_zero => set_zero,
    :set_led_mode => set_led_mode,
    :flash_led => flash_led,
    :info => _info,
    :show => dev -> sprint(show, dev),
    :modules => DAQQuantumX.module_info,
    :channel_info => DAQQuantumX.channel_info,
    :daqinfo => DAQQuantumX.daqinfo,
)

# operations that need no device (module discovery): op => function(args...; kw...)
function _scan_network(args...)
    # the scan blocks Julia for ~3 s, which would delay the block reads of running acquisitions
    any(s -> s.dev !== nothing && isreading(s.dev), values(SESSIONS)) &&
        error("scan_network is not possible while an acquisition is running on this server")
    return QuantumX.scan_network(args...)
end

const SERVEROPS = Dict{Symbol,Function}(
    :net_adapters => () -> QuantumX.net_adapters(),
    :scan_network => _scan_network,
    :scan_firewire => QuantumX.scan_firewire,
)

function _open(s::Session, name, ips; kw...)
    s.dev === nothing || error("this session already has a device open; close it first")
    ips = String.(collect(ips))
    for ip in ips
        haskey(INUSE, ip) && error("module $ip is in use by another client (session $(INUSE[ip]))")
    end
    foreach(ip -> INUSE[ip] = s.id, ips)          # reserve before connecting (which yields)
    try
        s.dev = DaqQuantumX(String(name), ips; kw...)
    catch
        foreach(ip -> delete!(INUSE, ip), ips)
        rethrow()
    end
    @info "opened $(join(ips, ", "))"
    return _info(s.dev)
end

function _close(s::Session)
    dev = s.dev
    dev === nothing && return nothing
    s.dev = nothing
    try
        close(dev)
    finally
        for (ip, id) in collect(INUSE)
            id == s.id && delete!(INUSE, ip)
        end
    end
    return nothing
end

function _call(s::Session, op::Symbol, args, kw)
    op === :open && return _open(s, args...; kw...)
    op === :close && return _close(s)
    op === :ping && return :pong
    g = get(SERVEROPS, op, nothing)
    g === nothing || return _plain(g(args...; kw...))
    f = get(DEVOPS, op, nothing)
    f === nothing && error("unknown operation :$op")
    dev = s.dev
    dev === nothing && error("no modules connected in this session")
    return _plain(f(dev, args...; kw...))
end

# ------------------------------------------------------------------ sessions

function _hello(sock, s::Session, token)
    req = readmsg(sock)
    ok = req isa Tuple && length(req) == 3 && req[1] === :hello && req[2] isa Tuple && length(req[2]) == 2
    ok || (writemsg(sock, (:error, "protocol error: expected hello", Tuple{Int64,String}[])); return false)
    version, tok = req[2]
    if version != PROTOCOL_VERSION
        writemsg(sock, (:error, "protocol version $version not supported (server: $PROTOCOL_VERSION); " *
                                "update DAQQuantumX or DAQQuantumXClient", Tuple{Int64,String}[]))
        return false
    end
    if token !== nothing && tok != token
        writemsg(sock, (:error, "wrong or missing token", Tuple{Int64,String}[]))
        @warn "session $(s.id) from $(s.peer): wrong token"
        return false
    end
    info = (server = "DAQQuantumX", protocol = PROTOCOL_VERSION,
            version = string(pkgversion(DAQQuantumX)), quantumx = string(pkgversion(QuantumX)),
            julia = string(VERSION), session = s.id)
    writemsg(sock, (:ok, info, _drain(s)))
    return true
end

function _session(sock::TCPSocket, s::Session, token)
    @info "session $(s.id): client $(s.peer) connected"
    try
        _hello(sock, s, token) || return
        while !eof(sock)
            req = readmsg(sock)
            (req isa Tuple && length(req) == 3 && req[1] isa Symbol && req[2] isa Tuple &&
             req[3] isa NamedTuple) || error("protocol error: malformed request")
            op, args, kw = req
            resp = try
                v = with_logger(ForwardLogger(s, current_logger())) do
                    _call(s, op, args, kw)
                end
                (:ok, v, _drain(s))
            catch e
                e isa InterruptException && rethrow()
                (:error, sprint(showerror, e), _drain(s))
            end
            try
                writemsg(sock, resp)
            catch e                               # value not encodable: report it instead
                e isa ArgumentError || rethrow()
                writemsg(sock, (:error, sprint(showerror, e), _drain(s)))
            end
        end
    catch e
        e isa Union{EOFError,Base.IOError} || @warn "session $(s.id): closed after an error" exception = e
    finally
        try
            _close(s)
        catch e
            @warn "session $(s.id): could not close the device" exception = e
        end
        close(sock)
        delete!(SESSIONS, s.id)
        @info "session $(s.id): client $(s.peer) disconnected"
    end
end

_isloopback(h::IPAddr) = h == ip"127.0.0.1" || h == ip"::1"

"""
    serve(; host = ip"127.0.0.1", port = 5600, token = ENV["QUANTUMX_SERVER_TOKEN"] or nothing)

Accept clients (DAQQuantumXClient.jl) until interrupted (Ctrl-C); then all sessions are closed
(acquisitions stopped, modules disconnected). `host = ip"0.0.0.0"` accepts clients from other
computers; give a `token` then, which clients must present.
"""
function serve(; kw...)
    with_logger(() -> _serve(; kw...), FlushLogger(current_logger()))
end

function _serve(; host::IPAddr = ip"127.0.0.1", port::Integer = DEFAULT_PORT,
               token::Union{Nothing,AbstractString} = get(ENV, "QUANTUMX_SERVER_TOKEN", nothing))
    token !== nothing && isempty(token) && (token = nothing)
    _isloopback(host) || token !== nothing ||
        @warn "accepting clients from the network without a token: anyone who can reach this " *
              "computer can control the modules (use --token)"
    srv = listen(host, port)
    @info "QuantumX server (DAQQuantumX $(pkgversion(DAQQuantumX)), protocol $PROTOCOL_VERSION) " *
          "listening on $host:$port$(token === nothing ? "" : ", token required"); Ctrl-C to stop"
    try
        while true
            sock = accept(srv)
            peer = try
                a, p = getpeername(sock); "$a:$p"
            catch
                "?"
            end
            s = Session(NEXT_ID[] += 1, peer, nothing, Tuple{Int64,String}[])
            SESSIONS[s.id] = s
            errormonitor(@async _session(sock, s, token))
        end
    catch e
        e isa InterruptException || rethrow()
    finally
        close(srv)
        for s in collect(values(SESSIONS))
            try
                _close(s)
            catch e
                @warn "session $(s.id): could not close the device" exception = e
            end
        end
        @info "QuantumX server stopped"
    end
    return nothing
end

const USAGE = """
    quantumx-server [--host 127.0.0.1] [--port $DEFAULT_PORT] [--token TOKEN]

    Serve QuantumX modules to DAQQuantumXClient.jl clients (e.g. 64-bit Julia).
    --host 0.0.0.0 accepts clients from other computers (then give a token; it can also be
    set in the environment variable QUANTUMX_SERVER_TOKEN). Ctrl-C stops the server."""

function (@main)(args)
    host, port, token = ip"127.0.0.1", DEFAULT_PORT, get(ENV, "QUANTUMX_SERVER_TOKEN", nothing)
    i = 1
    while i <= length(args)
        a = args[i]
        if a in ("-h", "--help")
            println(USAGE); return 0
        elseif a in ("--host", "--port", "--token") && i < length(args)
            v = args[i+1]
            a == "--host" ? (host = parse(IPAddr, v)) :
            a == "--port" ? (port = parse(Int, v)) : (token = v)
            i += 2
        else
            println(stderr, "unknown argument $a\n\n", USAGE); return 1
        end
    end
    Base.exit_on_sigint(false)
    serve(; host, port, token)
    return 0
end

end # module Server
