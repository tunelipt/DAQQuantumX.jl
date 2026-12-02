# Live view of DAQQuantumX acquisitions streamed by LiveStream.jl (64-bit Julia with GLMakie).
#
#   julia --project=examples/live examples/live/viewer.jl [options]
#
#   --host H        server address (default 127.0.0.1)
#   --port P        server port (default 5555)
#   --window S      seconds shown (default 10)
#   --channels a,b  show only these channels (default: all)
#   --points N      at most N points drawn per channel (min/max decimation; default 4000)
#
# Start it before or after the acquisition; it reconnects by itself. Close the window to quit.

using GLMakie, Sockets, Dates

function options(args)
    o = Dict{String,String}("host" => "127.0.0.1", "port" => "5555", "window" => "10",
                            "channels" => "", "points" => "4000")
    i = 1
    while i <= length(args)
        k = lstrip(args[i], '-')
        (haskey(o, k) && i < length(args)) || error("unknown option or missing value: $(args[i])")
        o[k] = args[i+1]
        i += 2
    end
    return o
end

# state shared by the reader task and the drawing loop
mutable struct Stream
    version::Int                 # incremented for each new acquisition (header)
    rate::Float64
    start::String
    names::Vector{String}
    units::Vector{String}
    buf::Vector{Vector{Float32}} # recent samples of each channel
    first::Int                   # sample number of buf[i][1]
    last::Int                    # sample number of the last sample received
    status::String
    window::Float64              # seconds to keep
end
Stream(window) = Stream(0, 1.0, "", String[], String[], Vector{Float32}[], 1, 0, "connecting…", window)

rstr(io) = String(read(io, read(io, Int32)))

function reader(s::Stream, host, port, isdone)
    while !isdone()
        sock = try
            connect(host, port)
        catch
            s.status = "waiting for $host:$port…"
            sleep(1)
            continue
        end
        s.status = "connected"
        try
            while !eof(sock)
                tag = Char(read(sock, UInt8))
                if tag == 'H'
                    rate, start = read(sock, Float64), rstr(sock)
                    nch = read(sock, Int32)
                    names, units = String[], String[]
                    for _ in 1:nch
                        push!(names, rstr(sock)); push!(units, rstr(sock))
                    end
                    s.rate, s.start, s.names, s.units = rate, start, names, units
                    s.buf = [Float32[] for _ in 1:nch]
                    s.first, s.last, s.status = 1, 0, "acquiring"
                    s.version += 1
                elseif tag == 'D'
                    first, nch, m = read(sock, Int64), read(sock, Int32), read(sock, Int32)
                    X = read!(sock, Matrix{Float32}(undef, nch, m))
                    if isempty(s.buf[1])
                        s.first = first
                    elseif first != s.last + 1             # should not happen
                        foreach(empty!, s.buf); s.first = first
                    end
                    for i in 1:nch
                        append!(s.buf[i], view(X, i, :))
                    end
                    s.last = first + m - 1
                    keep = ceil(Int, s.window * s.rate) + 1
                    if length(s.buf[1]) > 2keep            # drop old samples
                        d = length(s.buf[1]) - keep
                        foreach(b -> deleteat!(b, 1:d), s.buf)
                        s.first += d
                    end
                elseif tag == 'E'
                    s.status = "stopped"
                else
                    error("protocol error: unknown message '$tag'")
                end
            end
            s.status = "server closed"
        catch e
            s.status = "disconnected"
            isdone() || @warn "connection lost" exception = e
        finally
            close(sock)
        end
        sleep(1)
    end
end

# at most ~maxpts points: min and max of each bucket, in time order
function decimate(t0, dt, y, maxpts)
    n = length(y)
    n <= maxpts && return [Point2f(t0 + (j - 1) * dt, y[j]) for j in 1:n]
    k = cld(2n, maxpts)
    pts = Point2f[]
    sizehint!(pts, 2cld(n, k))
    for j in 1:k:n
        r = j:min(j + k - 1, n)
        lo, ilo = findmin(view(y, r)); hi, ihi = findmax(view(y, r))
        a, b = minmax(ilo, ihi)
        push!(pts, Point2f(t0 + (r[a] - 1) * dt, y[r[a]]), Point2f(t0 + (r[b] - 1) * dt, y[r[b]]))
    end
    return pts
end

function main(args; fig = Figure(size = (1200, 800)))
    o = options(args)
    window, maxpts = parse(Float64, o["window"]), parse(Int, o["points"])
    only = filter(!isempty, split(o["channels"], ','))
    s = Stream(window)
    screen = display(fig)
    errormonitor(@async reader(s, o["host"], parse(Int, o["port"]), () -> !isopen(screen)))
    shown, axes, lines, sel = -1, Axis[], Observable{Vector{Point2f}}[], Int[]
    title = Label(fig[1, 1], "")
    while isopen(screen)
        if s.version != shown                         # new acquisition: rebuild the plots
            shown = s.version
            empty!(fig); empty!(axes); empty!(lines)
            sel = isempty(only) ? collect(eachindex(s.names)) : [i for i in eachindex(s.names) if s.names[i] in only]
            ncol = max(1, cld(length(sel), 8))
            nrow = max(1, cld(length(sel), ncol))
            title = Label(fig[1, 1:ncol], ""; tellwidth = false, fontsize = 16)
            for (j, i) in enumerate(sel)
                ax = Axis(fig[1 + mod1(j, nrow), cld(j, nrow)]; ylabel = s.units[i], title = s.names[i],
                          xlabel = mod1(j, nrow) == nrow || j == length(sel) ? "time (s)" : "")
                p = Observable(Point2f[])
                lines!(ax, p)
                push!(axes, ax); push!(lines, p)
            end
        end
        n = isempty(s.buf) ? 0 : length(s.buf[1])
        need = ceil(Int, window * s.rate)
        n > need && (n = need)
        tlast = (s.last - 1) / s.rate
        for (j, i) in enumerate(sel)
            b = s.buf[i]
            y = view(b, length(b)-n+1:length(b))
            lines[j][] = decimate((s.last - n) / s.rate, 1 / s.rate, y, maxpts)
            axes[j].limits[] = (max(0, tlast - window), max(window, tlast), nothing, nothing)
            reset_limits!(axes[j])                     # y follows the data
        end
        title.text[] = isempty(s.names) ? s.status :
            "$(s.status) — start $(s.start), $(s.rate) Hz, t = $(round(max(tlast, 0), digits = 1)) s"
        sleep(0.05)
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(ARGS)
end
