"""
    LiveStream

Stream the data of a running `DaqQuantumX` acquisition over TCP to a live viewer
(`viewer.jl`, run in a 64-bit Julia with GLMakie, which does not work in 32-bit Julia).

```julia
include("path/to/examples/live/LiveStream.jl"); using .LiveStream
live = LiveServer(dev)            # background task; viewers can connect at any time
daqstart(dev) ...                 # every acquisition of `dev` is streamed
close(live)
```

The server only reads the device's data ([`daqpeek`](@ref)); acquisitions run the same with or
without viewers, and a viewer can be closed and started again at any time. A viewer that
connects during an acquisition first receives the last `backlog` seconds.

Protocol (little endian), from server to viewer:
* `'H'`, rate::Float64, start time (string), nch::Int32, nch × (name, unit) — a new acquisition
* `'D'`, first::Int64, nch::Int32, m::Int32, nch × m Float32 (column-major: sample by sample)
  — samples `first:first+m-1` (1 = first sample of the acquisition)
* `'E'` — the acquisition has ended
Strings are an Int32 length followed by UTF-8 bytes.
"""
module LiveStream

using Sockets, Dates
using DAQQuantumX
import DAQQuantumX: fparam

export LiveServer, DEFAULT_PORT

const DEFAULT_PORT = 5555

mutable struct Client
    sock::TCPSocket
    acq::Union{Task,Nothing}     # acquisition whose header was sent
    next::Int                    # next sample to send
    ended::Bool                  # 'E' sent
end

mutable struct LiveServer
    dev::DaqQuantumX
    server::Sockets.TCPServer
    clients::Vector{Client}
    interval::Float64
    backlog::Float64
    tasks::Vector{Task}
end

"""
    LiveServer(dev; port = 5555, host = ip"127.0.0.1", interval = 0.1, backlog = 10)

Start streaming the acquisitions of `dev` to viewers connecting to `host:port`: new samples
every `interval` s; a viewer that connects during an acquisition first gets the last
`backlog` s. Use `host = ip"0.0.0.0"` to allow viewers on other computers. Stop with `close`.
"""
function LiveServer(dev::DaqQuantumX; port::Integer = DEFAULT_PORT, host::IPAddr = ip"127.0.0.1",
                    interval::Real = 0.1, backlog::Real = 10)
    srv = listen(host, port)
    ls = LiveServer(dev, srv, Client[], interval, backlog, Task[])
    push!(ls.tasks, errormonitor(@async _accept_loop(ls)))
    push!(ls.tasks, errormonitor(@async _send_loop(ls)))
    @info "LiveStream: viewers can connect to $host:$port"
    return ls
end

function Base.close(ls::LiveServer)
    close(ls.server)
    foreach(c -> close(c.sock), ls.clients)
    empty!(ls.clients)
    return nothing
end

Base.show(io::IO, ls::LiveServer) =
    print(io, "LiveServer(", isopen(ls.server) ? "open" : "closed", ", ", length(ls.clients), " viewer(s))")

function _accept_loop(ls::LiveServer)
    while isopen(ls.server)
        sock = try
            accept(ls.server)
        catch
            break                # server closed
        end
        push!(ls.clients, Client(sock, nothing, 1, false))
    end
end

function _send_loop(ls::LiveServer)
    while isopen(ls.server)
        try
            _send_all(ls)
        catch e
            @warn "LiveStream" exception = e
        end
        sleep(ls.interval)
    end
end

_wstr(io, s) = (b = codeunits(String(s)); write(io, Int32(length(b)), b))

function _header(dev)
    io = IOBuffer()
    write(io, UInt8('H'), Float64(fparam(dev.config, "rate")))
    _wstr(io, string(dev.task.time))
    names, units = daqchannels(dev), daqunits(dev)
    write(io, Int32(length(names)))
    for (n, u) in zip(names, units)
        _wstr(io, n); _wstr(io, u)
    end
    return take!(io)
end

function _data(first, X)
    io = IOBuffer()
    write(io, UInt8('D'), Int64(first), Int32(size(X, 1)), Int32(size(X, 2)), X)
    return take!(io)
end

function _send_all(ls::LiveServer)
    dev = ls.dev
    acq = dev.task.task
    reading, n = isreading(dev), samplesread(dev)
    (reading || n > 0) || return      # nothing acquired yet (or a start in progress)
    for c in copy(ls.clients)
        try
            if c.acq !== acq
                write(c.sock, _header(dev))
                c.acq, c.ended = acq, false
                c.next = max(1, n - round(Int, ls.backlog * fparam(dev.config, "rate")) + 1)
            end
            X = daqpeek(dev, c.next)
            if size(X, 2) > 0
                write(c.sock, _data(c.next, X))
                c.next += size(X, 2)
            end
            if !reading && !c.ended
                write(c.sock, UInt8('E'))
                c.ended = true
            end
        catch                            # viewer gone
            close(c.sock)
            filter!(!==(c), ls.clients)
        end
    end
end

end # module
