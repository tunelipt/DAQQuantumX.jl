"""
    DAQQuantumX

[DAQCore](https://github.com/tunelipt/DAQCore.jl) interface to HBM QuantumX modules,
built on [QuantumX.jl](https://github.com/tunelipt/QuantumX.jl).

A [`DaqQuantumX`](@ref) device acquires selected connectors of one or more modules at a
common output rate. Several modules are started together and their data aligned by time
stamp (the modules must be synchronized, e.g. FireWire: one `SYNCMASTER`, the others `SLAVE`).
Besides the output rate ([`daqconfigdev`](@ref)), the filters, sensors and zero of the selected
channels can be set with [`set_filter`](@ref), [`set_sensor`](@ref) and [`set_zero`](@ref);
[`flash_led`](@ref) and [`set_led_mode`](@ref) blink their connector LEDs.
QuantumX's `scan_network`, `scan_firewire` and `net_adapters` are reexported to find modules.
"""
module DAQQuantumX

using Dates
using DAQCore
import QuantumX
import QuantumX: QXDevice, PARVIEW_CONNECTORPARAM, PARVIEW_SYSPARAM, signal_path, set_filter, set_sensor, set_zero,
               set_led_mode, flash_led, net_adapters, scan_network, scan_firewire

export DaqQuantumX, sync_status, analog_connectors, module_info, channel_info, daqinfo, set_filter, set_sensor, set_zero, set_led_mode, flash_led
export net_adapters, scan_network, scan_firewire        # from QuantumX: find modules
export daqaddinput, daqconfig, daqconfigdev, daqstart, daqread, daqacquire, daqstop,
       isreading, samplesread, numchannels, daqchannels, daqunits, devname, devtype, daqpeek

const NTP = 2.0^32                       # NTP time stamps: seconds × 2^32
const MAX_BYTES_PER_MODULE = 1_000_000   # block request limit per module, see `_blocksize`
const VIEW = PARVIEW_CONNECTORPARAM
# Pause between an output rate change and the start of an acquisition. Started right after the
# rate was lowered, an MX840 (fw 1.5.12) rejected the start time (ERR_DAQ_TRIGTIME, 4 of 7
# starts) or rebooted; with 2 s, 12 of 12 starts worked (2026-12-02, 50 → 20 → 10 → 5 Hz).
const RATE_SETTLE = 2.0

"""
    DaqQuantumX(name, ips; port)
    DaqQuantumX(name, devices::Vector{QXDevice})

Data acquisition device made of one or more QuantumX modules.

With IP addresses the modules are connected; with `QXDevice`s, already connected modules are
used. Initially all connectors in analog input mode are acquired; select others with
[`daqaddinput`](@ref). Set the output rate and duration with [`daqconfigdev`](@ref), then
acquire with [`daqacquire`](@ref) or [`daqstart`](@ref)/[`daqread`](@ref).
`close(dev)` disconnects the modules.

If there are several modules, one must be the sync master (`SyncStatus` = SYNCMASTER) and the
others slaves; otherwise a warning is printed: their clocks are then independent and the data
are aligned only roughly (start within ~0.1 s).

Fields:

* `name` – device name ([`devname`](@ref))
* `devtype` – `"QuantumX"`
* `devices` – the modules (`QXDevice`)
* `master` – index of the sync master in `devices` (its clock gives the common start time)
* `chans` – channels; the physical channels are `(module index, connector)` tuples
* `units` – unit of each channel
* `config` – `DaqConfig` with `rate` (Hz), `time` (s) and `nsamples` (0: until `daqstop`)
* `task` – `DaqTask` of the running or last acquisition
* `data`, `tfirst` – samples of each channel and time stamp (NTP, module clock) of its first sample
* `t0` – common start time (NTP, module clock) of the last acquisition

## Example

```julia
dev = DaqQuantumX("strain", ["192.168.0.219", "192.168.0.217", "192.168.0.218"])
daqaddinput(dev, [1:8, [1], 1:8])          # connectors of each module
daqconfigdev(dev; rate = 2400, time = 10)
X = daqacquire(dev)                        # MeasData, channels × samples
close(dev)
```
"""
mutable struct DaqQuantumX <: AbstractInputDev
    "Device name"
    name::String
    "Device type"
    devtype::String
    "Modules used"
    devices::Vector{QXDevice}
    "Index of the sync master in `devices`"
    master::Int
    "Channels; physical channels are (module index, connector) tuples"
    chans::DaqChannels{Vector{Tuple{Int,Int}}}
    "Unit of each channel"
    units::Vector{String}
    "Configuration: rate (Hz), time (s), nsamples"
    config::DaqConfig
    "Data acquisition task"
    task::DaqTask
    "Samples of each channel (current or last acquisition)"
    data::Vector{Vector{Float32}}
    "Time stamp (NTP, module clock) of the first sample of each channel; 0 = none yet"
    tfirst::Vector{UInt64}
    "Common start time (NTP, module clock) of the last acquisition"
    t0::UInt64
    "Computer time (`time()`) of the last output rate change; `daqstart` waits `RATE_SETTLE` s after it"
    tchanged::Float64
end

DAQCore.devname(dev::DaqQuantumX) = dev.name
DAQCore.devtype(dev::DaqQuantumX) = dev.devtype
DAQCore.numchannels(dev::DaqQuantumX) = numchannels(dev.chans)
DAQCore.daqchannels(dev::DaqQuantumX) = daqchannels(dev.chans)
DAQCore.daqunits(dev::DaqQuantumX) = dev.units
DAQCore.isreading(dev::DaqQuantumX) = isreading(dev.task)
"Number of (aligned) samples per channel acquired so far."
DAQCore.samplesread(dev::DaqQuantumX) = samplesread(dev.task)

function DaqQuantumX(name::AbstractString, devices::AbstractVector{QXDevice})
    isempty(devices) && throw(ArgumentError("at least one module is needed"))
    status = sync_status.(devices)
    master = findfirst(==("SYNCMASTER"), status)
    if length(devices) > 1 && (master === nothing || any(st -> st ∉ ("SYNCMASTER", "SLAVE"), status))
        @warn "the modules do not report a sync master with slaves; their clocks are independent " *
              "and the data are only roughly aligned (start within ~0.1 s)" modules =
              [d.ip => st for (d, st) in zip(devices, status)]
    end
    chans = DaqChannels(String[], Tuple{Int,Int}[])
    dev = DaqQuantumX(String(name), "QuantumX", collect(devices), something(master, 1), chans,
                      String[], DaqConfig(), DaqTask(), Vector{Float32}[], UInt64[], 0, 0.0)
    daqaddinput(dev)
    return dev
end

function DaqQuantumX(name::AbstractString, ips::AbstractVector{<:AbstractString};
                     port::Integer = QuantumX.QX_DEFAULT_PORT)
    devices = QXDevice[]
    try
        for ip in ips
            push!(devices, QuantumX.connect(ip; port))
        end
        return DaqQuantumX(name, devices)
    catch
        foreach(_disconnect, devices)
        rethrow()
    end
end

DaqQuantumX(name::AbstractString, ip::AbstractString; kw...) = DaqQuantumX(name, [ip]; kw...)

function _disconnect(d::QXDevice)
    try
        QuantumX.disconnect(d)
    catch e
        @warn "could not disconnect $(d.ip)" exception = e
    end
end

"Stop a running acquisition and disconnect all modules."
function Base.close(dev::DaqQuantumX)
    isreading(dev) && daqstop(dev)
    foreach(_disconnect, dev.devices)
    return nothing
end

function Base.show(io::IO, dev::DaqQuantumX)
    println(io, "DaqQuantumX \"", dev.name, "\": ", length(dev.devices), " module(s), ",
            numchannels(dev), " channel(s)")
    for (k, d) in enumerate(dev.devices)
        cs = [c for (m, c) in dev.chans.physchans if m == k]
        println(io, "  ", k, ": ", d.ip, k == dev.master ? " (master)" : "", ", connectors ",
                isempty(cs) ? "none" : join(cs, ","))
    end
    if fhaskey(dev.config, "rate")
        n = iparam(dev.config, "nsamples")
        print(io, "  rate ", fparam(dev.config, "rate"), " Hz, ",
              n == 0 ? "continuous (until daqstop)" : "$(fparam(dev.config, "time")) s = $n samples")
    else
        print(io, "  not configured (daqconfigdev)")
    end
    isreading(dev) && print(io, ", reading")
end

# ------------------------------------------------------------------ module information

"""
    sync_status(dev::QXDevice) -> String

`SyncStatus` of a module from its system parameters: `"SYNCMASTER"`, `"SLAVE"`, `"SINGLE"`
or `"unknown"`.
"""
function sync_status(d::QXDevice)
    m = match(r"<SyncStatus>([^<]*)</SyncStatus>", QuantumX.read_xml(d, PARVIEW_SYSPARAM))
    return m === nothing ? "unknown" : uppercase(m[1])
end

"""
    analog_connectors(dev::QXDevice) -> Vector{Int}

Connectors of a module that are in analog input mode.
"""
analog_connectors(d::QXDevice) =
    sort!(unique!([parse(Int, m[1]) for m in
                   eachmatch(r"<Connector(\d+)><Mode choice=\"AnalogInChannel\">", QuantumX.read_xml(d, VIEW))]))

_signal_params(d::QXDevice, c) =
    QuantumX.parse_xml(QuantumX.stSignalParams, QuantumX.read_xml_section(d, VIEW, signal_path(c)))

function _unit(p)
    u = QuantumX.cstring(p.OutputUnitUsr)
    return isempty(u) ? QuantumX.unit_name(p.OutputUnit) : u
end

_rate(d::QXDevice, c) = QuantumX.read_parameter(d, VIEW, signal_path(c), "OutputRate")

# ------------------------------------------------------------------ channels

"""
    daqaddinput(dev::DaqQuantumX; names = nothing)
    daqaddinput(dev::DaqQuantumX, connectors; names = nothing)
    daqaddinput(dev::DaqQuantumX, ip => connectors, ...; names = nothing)

Select the connectors to acquire; replaces the previous selection.

* without `connectors`: all connectors in analog input mode of all modules;
* `connectors`: one collection per module in the order of `dev.devices`
  (e.g. `[1:8, [1], Int[]]`; empty: module not used);
* pairs `ip => connectors`: modules not named are not used.

Channel names are `names` (a vector with one name per channel) or `"M<k>C<c>"`
(module index `k`, connector `c`). The unit of each channel is read from the module. If an
output rate was configured ([`daqconfigdev`](@ref)), it is also written to the new channels.
"""
DAQCore.daqaddinput(dev::DaqQuantumX; names = nothing) =
    daqaddinput(dev, [analog_connectors(d) for d in dev.devices]; names)

function DAQCore.daqaddinput(dev::DaqQuantumX, p1::Pair, ps::Pair...; names = nothing)
    conns = [Int[] for _ in dev.devices]
    for (ip, cs) in (p1, ps...)
        k = findfirst(d -> d.ip == ip, dev.devices)
        k === nothing && throw(ArgumentError("module $ip is not part of this device"))
        append!(conns[k], cs)
    end
    return daqaddinput(dev, conns; names)
end

function DAQCore.daqaddinput(dev::DaqQuantumX, connectors::AbstractVector; names = nothing)
    isreading(dev) && error("cannot change the channels while reading")
    length(connectors) == length(dev.devices) ||
        throw(ArgumentError("one connector list per module needed ($(length(dev.devices))), got $(length(connectors))"))
    phys = Tuple{Int,Int}[(k, Int(c)) for (k, cs) in enumerate(connectors) for c in cs]
    isempty(phys) && throw(ArgumentError("no connectors selected"))
    allunique(phys) || throw(ArgumentError("a connector is selected more than once"))
    chnames = names === nothing ? ["M$(k)C$(c)" for (k, c) in phys] : string.(collect(names))
    length(chnames) == length(phys) ||
        throw(ArgumentError("$(length(phys)) channels but $(length(chnames)) names"))
    allunique(chnames) || throw(ArgumentError("channel names must be unique"))

    units = [_unit(_signal_params(dev.devices[k], c)) for (k, c) in phys]
    dev.chans = DaqChannels(chnames, phys)
    dev.units = units
    fhaskey(dev.config, "rate") && _setrate!(dev, fparam(dev.config, "rate"))
    return nothing
end

# ------------------------------------------------------------------ configuration

"""
    daqconfigdev(dev::DaqQuantumX; rate = 2400, time = 10)

Set the output rate (Hz) of all selected connectors and the measuring time (s).
`time = 0` acquires until [`daqstop`](@ref).

The module rounds a rate up to the next supported value (MX840: ..., 600, 1200, 2400,
4800, 9600, 19200) and a lowpass filter may limit it; the rate is read back and the actual
value is used (with a warning if it differs). All selected connectors must end up at the
same rate, otherwise an error is thrown.
"""
function DAQCore.daqconfigdev(dev::DaqQuantumX; rate::Real = 2400, time::Real = 10)
    isreading(dev) && error("cannot configure while reading")
    rate > 0 || throw(ArgumentError("rate must be positive"))
    time >= 0 || throw(ArgumentError("time must be >= 0"))
    numchannels(dev) > 0 || error("no channels selected (daqaddinput)")
    fs = _setrate!(dev, rate)
    fparam!(dev.config, "reqrate", Float64(rate))   # requested; `set_filter` tries it again
    fparam!(dev.config, "rate", fs)
    fparam!(dev.config, "time", time)
    iparam!(dev.config, "nsamples", round(Int, time * fs))
    return nothing
end

"""
    daqconfig(dev::DaqQuantumX; rate or dt, time or nsamples)

Generic DAQCore configuration; see [`daqconfigdev`](@ref). `nsamples = 0` (or `time = 0`)
acquires until [`daqstop`](@ref).
"""
function DAQCore.daqconfig(dev::DaqQuantumX; kw...)
    haskey(kw, :rate) && haskey(kw, :dt) && throw(ArgumentError("give either `rate` or `dt`"))
    haskey(kw, :time) && haskey(kw, :nsamples) && throw(ArgumentError("give either `time` or `nsamples`"))
    rate = haskey(kw, :rate) ? kw[:rate] : haskey(kw, :dt) ? 1 / kw[:dt] :
           throw(ArgumentError("`rate` or `dt` is required"))
    if haskey(kw, :nsamples)
        daqconfigdev(dev; rate, time = 0)
        n = Int(kw[:nsamples])
        iparam!(dev.config, "nsamples", n)
        fparam!(dev.config, "time", n / fparam(dev.config, "rate"))
    else
        daqconfigdev(dev; rate, time = get(kw, :time, 10))
    end
    return nothing
end

# indices of the selected channels given by name or number (`nothing`: all)
_chanindices(dev::DaqQuantumX, ::Nothing) = collect(1:numchannels(dev))
_chanindices(dev::DaqQuantumX, ch::Union{Integer,AbstractString}) = _chanindices(dev, [ch])
function _chanindices(dev::DaqQuantumX, chs)
    names, n = daqchannels(dev), numchannels(dev)
    idx = map(collect(chs)) do ch
        if ch isa AbstractString
            i = findfirst(==(ch), names)
            i === nothing && throw(ArgumentError("no channel \"$ch\" (channels: $(join(names, ", ")))"))
            i
        else
            1 <= ch <= n || throw(ArgumentError("channel number $ch out of 1..$n"))
            Int(ch)
        end
    end
    return unique!(idx)
end

"""
    set_filter(dev::DaqQuantumX, channels = nothing; type = :lowpass, characteristic = nothing,
               freq = nothing) -> Vector{stSignalParams}

Set the filter of the selected channels (`nothing`: all; or channel names/numbers) with
QuantumX's `set_filter` and return the signal parameters read back. `type` is `:lowpass`,
`:highpass` or `:off`; `characteristic` `:bessel` or `:butterworth`; `freq` the cutoff in Hz
(`nothing` keeps the current value).

The modules reduce the samples to the output rate without anti-aliasing, so for a clean
signal choose a lowpass cutoff well below half the output rate. A low cutoff may lower the
output rate; if the device is configured ([`daqconfigdev`](@ref)), the rate requested there
is written again and read back, and the configuration is updated to the actual rate (with a
warning if it is lower). Raising the cutoff later brings the requested rate back.
Filters delay the signal and the time stamps are not corrected: use the same filter on
channels that are compared in time.

```julia
set_filter(dev; characteristic = :butterworth, freq = 100)    # all channels
set_filter(dev, ["u1", "u2"]; type = :off)
```
"""
function set_filter(dev::DaqQuantumX, channels = nothing; kw...)
    isreading(dev) && error("cannot change filters while reading")
    numchannels(dev) > 0 || error("no channels selected (daqaddinput)")
    idx = _chanindices(dev, channels)
    phys = dev.chans.physchans
    for i in idx
        set_filter(dev.devices[phys[i][1]], phys[i][2]; kw...)
    end
    _reapply_rate!(dev)
    return [_signal_params(dev.devices[phys[i][1]], phys[i][2]) for i in idx]
end

"""
    set_sensor(dev::DaqQuantumX, channels = nothing; type, range, excitation, bridge, wiring,
               tc, pt, scale, unit) -> Vector{stSensor}

Change the sensor settings of the selected channels (`nothing`: all; or channel names/numbers)
with QuantumX's `set_sensor` (see there for the keywords) and return the settings read back.
Only the given keywords change. The module rounds ranges up and keeps values it does not
support; every difference is reported in a warning. The channel units ([`daqunits`](@ref))
are updated, and the output rate is checked as in [`set_filter`](@ref).

A zero offset (`QuantumX.set_zero`) is kept in the old physical units and subtracted after the
new scaling, so zero the channels again after changing type, scaling or unit (warned). To go
back, save the connectors first with `QuantumX.channel_xml` and write them back with
`QuantumX.restore_channel`.

```julia
set_sensor(dev; type = :bridge, bridge = :full, excitation = 2.5, wiring = 6, range = 5)
set_sensor(dev, "p1"; scale = (0 => 0, 10 => 250), unit = "bar")
```
"""
function set_sensor(dev::DaqQuantumX, channels = nothing; kw...)
    isreading(dev) && error("cannot change sensors while reading")
    numchannels(dev) > 0 || error("no channels selected (daqaddinput)")
    idx = _chanindices(dev, channels)
    phys = dev.chans.physchans
    sensors = map(idx) do i
        k, c = phys[i]
        s = set_sensor(dev.devices[k], c; kw...)
        dev.units[i] = _unit(_signal_params(dev.devices[k], c))
        s
    end
    _reapply_rate!(dev)
    return sensors
end

"""
    set_zero(dev::DaqQuantumX, channels = nothing; target = nothing) -> Vector{Float64}

Zero (tare) the selected channels (`nothing`: all; or channel names/numbers) with QuantumX's
`set_zero`: the module stores the current value as offset, so the channel then reads 0, or
`target` (one value for all channels, or one per selected channel). Returns the zero offsets
the modules stored (physical units, subtracted from the scaled value).

The offset belongs to the current scaling: zero again after changing a channel's sensor type,
scaling or unit. To undo, save the connectors first with `QuantumX.channel_xml` and write them
back with `QuantumX.restore_channel`.

```julia
set_zero(dev)                          # all channels read 0 now
set_zero(dev, ["f1", "f2"]; target = [0, 9.81])
```
"""
function set_zero(dev::DaqQuantumX, channels = nothing; target = nothing)
    isreading(dev) && error("cannot zero while reading")
    numchannels(dev) > 0 || error("no channels selected (daqaddinput)")
    idx = _chanindices(dev, channels)
    targets = target === nothing ? fill(nothing, length(idx)) :
              target isa Real ? fill(target, length(idx)) : collect(target)
    length(targets) == length(idx) ||
        throw(ArgumentError("$(length(idx)) channels but $(length(targets)) targets"))
    phys = dev.chans.physchans
    for (i, t) in zip(idx, targets)
        k, c = phys[i]
        set_zero(dev.devices[k], c; target = t)
    end
    return [_zero_offset(dev.devices[phys[i][1]], phys[i][2]) for i in idx]
end

"""
    set_led_mode(dev::DaqQuantumX, [channels,] mode)

Set the connector LEDs of the selected channels (all, or channel names/numbers) with
QuantumX's `set_led_mode`: `mode` is `:green`, `:orange` or `:red` (blinking) or `:normal`
(the LED shows the status again). The LEDs blink until they are set back to `:normal`, even
after the device is closed; see [`flash_led`](@ref).

```julia
set_led_mode(dev, ["f1", "f2"], :orange)
set_led_mode(dev, :normal)              # all channels
```
"""
set_led_mode(dev::DaqQuantumX, mode::Union{Symbol,Integer}) = set_led_mode(dev, nothing, mode)
function set_led_mode(dev::DaqQuantumX, channels, mode::Union{Symbol,Integer})
    isreading(dev) && error("cannot set LEDs while reading")
    numchannels(dev) > 0 || error("no channels selected (daqaddinput)")
    QuantumX._led_mode(mode)    # check before touching any LED
    phys = dev.chans.physchans
    for i in _chanindices(dev, channels)
        set_led_mode(dev.devices[phys[i][1]], phys[i][2], mode)
    end
    return nothing
end

"""
    flash_led(dev::DaqQuantumX, channels = nothing; color = :green, duration = 5)

Make the connector LEDs of the selected channels (all, or channel names/numbers) blink
together for `duration` seconds, then set them back to `:normal`, e.g. to find which
connector a channel is. `color` is `:green`, `:orange` or `:red`. The LEDs are reset even if
the wait is interrupted (Ctrl-C).

```julia
flash_led(dev, "force")
flash_led(dev; color = :red, duration = 10)
```
"""
function flash_led(dev::DaqQuantumX, channels = nothing; color::Symbol = :green, duration::Real = 5)
    isreading(dev) && error("cannot set LEDs while reading")
    numchannels(dev) > 0 || error("no channels selected (daqaddinput)")
    color === :normal && throw(ArgumentError("color must be :green, :orange or :red"))
    mode = QuantumX._led_mode(color)
    phys = dev.chans.physchans
    leds = [phys[i] for i in _chanindices(dev, channels)]
    done = eltype(leds)[]
    try
        for (k, c) in leds
            set_led_mode(dev.devices[k], c, mode)
            push!(done, (k, c))
        end
        sleep(duration)
    finally
        for (k, c) in done
            try
                set_led_mode(dev.devices[k], c, :normal)
            catch e
                @warn "could not reset LED of connector $c on $(dev.devices[k].ip)" exception = e
            end
        end
    end
    return nothing
end

# zero offset of a connector (physical units), from its channel XML
_zero_offset(d::QXDevice, c) = _zero_offset(QuantumX.channel_xml(d, c))
function _zero_offset(xml::AbstractString)
    m = match(r"<ZeroOffset>.*?<Offset>([^<]*)</Offset>"s, xml)
    return m === nothing ? 0.0 : something(tryparse(Float64, m[1]), 0.0)
end

# ------------------------------------------------------------------ information

"""
    module_info(dev::DaqQuantumX) -> Vector{NamedTuple}

The modules of the device: `ip`, `master` (sync master of the device), `sync` (`SyncStatus`)
and `analog` (connectors in analog input mode).
"""
module_info(dev::DaqQuantumX) =
    [(ip = d.ip, master = k == dev.master, sync = sync_status(d), analog = analog_connectors(d))
     for (k, d) in enumerate(dev.devices)]

"""
    channel_info(dev::DaqQuantumX, channel) -> Dict{String,Any}
    channel_info(dev::DaqQuantumX, channels = nothing) -> Vector{Dict{String,Any}}

Configuration of a channel (name or number), or of the selected channels (`nothing`: all), as
read from the modules (one request per channel):

* `"name"`, `"module"` (IP address), `"connector"`, `"label"` (the module's channel name),
  `"unit"`, `"rate"` (output rate, Hz), `"zero"` (zero offset, subtracted after scaling)
* `"sensor"`: `"type"` (`"voltage"`, `"current"`, `"bridge"`, `"thermocouple"`, `"pt"`,
  `"potentiometer"`, …), `"range"`, `"unit"`, `"scaling"` (`"zerospan"`, `"gain"`,
  `"internal"`, …) and, where they apply, `"excitation"` (V), `"bridge"` (`"full"`, `"half"`,
  `"quarter"`), `"wiring"`, `"tc"`, `"pt"`, `"supply"`, `"name"` (sensor name);
  for ZeroSpan `"scale"` = `[[e1, p1], [e2, p2]]` (two points of the line, as `scale` of
  `set_sensor`), for Gain `"m"` and `"b"` as stored in the module
* `"filter"`: `"type"` (`"off"`, `"lowpass"`, `"highpass"`) and, unless off,
  `"characteristic"` (`"bessel"`, `"butterworth"`) and `"freq"` (cutoff, Hz)

The names and values follow the keywords of [`set_sensor`](@ref) and [`set_filter`](@ref).
Plain values only, so the result can be stored with the data (JSON, HDF5, …).
"""
function channel_info(dev::DaqQuantumX, channels = nothing)
    numchannels(dev) > 0 || error("no channels selected (daqaddinput)")
    idx = _chanindices(dev, channels)
    info = [_channel_info(dev, i) for i in idx]
    return channels isa Union{Integer,AbstractString} ? only(info) : info
end

"""
    daqinfo(dev::DaqQuantumX) -> Dict{String,Any}

Configuration of the device and all its channels, as read from the modules:

* `"name"`, `"devtype"`
* `"rate"` (Hz), `"time"` (s) and `"nsamples"` (`0`: until `daqstop`) once configured
  ([`daqconfigdev`](@ref))
* `"modules"`: one Dict per module: `"ip"`, `"master"` (sync master of the device), `"sync"`
  (`SyncStatus`)
* `"channels"`: one Dict per channel in channel order, as from [`channel_info`](@ref)

Plain values only, e.g. to store with the measured data.
"""
function daqinfo(dev::DaqQuantumX)
    info = Dict{String,Any}("name" => dev.name, "devtype" => dev.devtype,
        "modules" => [Dict{String,Any}("ip" => d.ip, "master" => k == dev.master, "sync" => sync_status(d))
                      for (k, d) in enumerate(dev.devices)],
        "channels" => numchannels(dev) > 0 ? channel_info(dev) : Dict{String,Any}[])
    c = dev.config
    if fhaskey(c, "rate")
        info["rate"], info["time"], info["nsamples"] = fparam(c, "rate"), fparam(c, "time"), iparam(c, "nsamples")
    end
    return info
end

const _XMLHEAD = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
_section(xml, tag) = (m = match(Regex("<$tag[ >].*</$tag>", "s"), xml); m === nothing ? nothing : _XMLHEAD * m.match)
_tag(xml, tag) = (m = match(Regex("<$tag>([^<]*)</$tag>"), xml); m === nothing ? nothing : m[1])
_tagnum(xml, tag) = (s = _tag(xml, tag); s === nothing ? nothing : tryparse(Float64, s))
# name of an enum value in one of QuantumX's name tables (e.g. BRIDGETYPE_FULL -> "full")
_name(table, x) = (k = findfirst(==(x), table); k === nothing ? nothing : String(k))
_usrunit(code, usr) = (u = QuantumX.cstring(usr); isempty(u) ? QuantumX.unit_name(code) : u)

function _channel_info(dev::DaqQuantumX, i::Integer)
    k, c = dev.chans.physchans[i]
    d = dev.devices[k]
    info = _xml_info(QuantumX.channel_xml(d, c))
    info["name"], info["module"], info["connector"] = daqchannels(dev)[i], d.ip, Int(c)
    return info
end

# configuration from a connector's channel XML (`QuantumX.channel_xml`)
function _xml_info(xml::AbstractString)
    sxml = _section(xml, "Sensor")
    s = QuantumX.parse_xml(QuantumX.stSensor, sxml)
    p = QuantumX.parse_xml(QuantumX.stSignalParams, _section(xml, "SyncSignal"))
    return Dict{String,Any}("label" => something(_tag(xml, "ChannelName"), ""), "unit" => _unit(p),
                            "rate" => p.OutputRate, "zero" => _zero_offset(xml),
                            "sensor" => _sensor_info(s, sxml), "filter" => _filter_info(p))
end

function _sensor_info(s, sxml)
    Q = QuantumX
    T = s.Type
    info = Dict{String,Any}(
        "type" => something(_name(Q.SENSOR_TYPES, T), lowercase(replace(string(T), "SENSOR" => ""))),
        "unit" => _usrunit(s.PhysUnit, s.PhysUnitUsr))
    s.MaxElecVal < 1e99 && (info["range"] = s.MaxElecVal)    # (Pt sensors report 1e100)
    wiring(w) = w == Q.WIRING_UNKNOWN ? nothing : Int(w)
    opt!(key, v) = v === nothing || (info[key] = v)
    if T == Q.BRIDGESENSOR || T == Q.INDBRIDGESENSOR
        b = T == Q.BRIDGESENSOR ? s.Bridge : s.IndBridge
        info["excitation"] = b.ExcitAmpl
        opt!("bridge", _name(Q.BRIDGE_TYPES, b.BridgeType))
        opt!("wiring", wiring(b.Wiring))
    elseif T == Q.THERMOCOUPLE
        opt!("tc", _name(Q.TC_TYPES, s.ThermoCouple.Type))
    elseif T == Q.PTSENSOR
        opt!("pt", get(Dict(Q.PTTYPE_10 => 10, Q.PTTYPE_100 => 100, Q.PTTYPE_500 => 500, Q.PTTYPE_1000 => 1000),
                       s.Pt.Type, nothing))
        opt!("wiring", wiring(s.Pt.Wiring))
    elseif T == Q.POTISENSOR
        info["resistance"] = s.Poti.Resistance
        opt!("wiring", wiring(s.Poti.Wiring))
    end
    s.Supply > 0 && (info["supply"] = s.Supply)
    name = Q.cstring(s.Identification.SensorName)
    isempty(name) || (info["name"] = name)
    # scaling from the XML (HBM_XUTIL_ParseSensor does not know Gain)
    m = match(r"<Scalingtype choice=\"([^\"]+)\">(.*?)</Scalingtype>"s, sxml)
    info["scaling"] = m === nothing ? "unknown" : lowercase(m[1])
    if info["scaling"] == "zerospan"
        e0, es, ps = _tagnum(m[2], "ElecZero"), _tagnum(m[2], "ElecSpan"), _tagnum(m[2], "PhysSpan")
        nothing in (e0, es, ps) || (info["scale"] = [[e0, 0.0], [e0 + es, ps]])
    elseif info["scaling"] == "gain"
        opt!("m", _tagnum(m[2], "m"))
        opt!("b", _tagnum(m[2], "b"))
    end
    return info
end

function _filter_info(p)
    Q = QuantumX
    t = something(_name(Q.FILTER_TYPES, p.FilterType), "unknown")
    t == "off" && return Dict{String,Any}("type" => t)
    return Dict{String,Any}("type" => t, "freq" => p.FiltFreq,
                            "characteristic" => something(_name(Q.FILTER_CHARACTS, p.FiltCharact), "unknown"))
end

# After a filter or sensor change: let the modules settle before the next start, write the
# rate requested in `daqconfigdev` again (the change may have lowered it) and keep the
# configuration at the actual rate.
function _reapply_rate!(dev::DaqQuantumX)
    dev.tchanged = time()
    fhaskey(dev.config, "rate") || return nothing
    rate = fparam(dev.config, fhaskey(dev.config, "reqrate") ? "reqrate" : "rate")
    fs = _setrate!(dev, rate)
    if fs != fparam(dev.config, "rate")
        fparam!(dev.config, "rate", fs)
        iparam!(dev.config, "nsamples", round(Int, fparam(dev.config, "time") * fs))
    end
    return nothing
end

# Write the output rate to all selected connectors and read it back. On a module, rates are
# lowered from the highest connector down and raised from connector 1 up: an MX840 keeps
# connector 1 at a rate >= the other connectors'. Returns the common actual rate.
function _setrate!(dev::DaqQuantumX, rate::Real)
    phys = dev.chans.physchans
    for (k, d) in enumerate(dev.devices)
        cs = sort!([c for (m, c) in phys if m == k])
        isempty(cs) && continue
        old = Dict(c => _rate(d, c) for c in cs)
        for c in reverse(cs)
            old[c] > rate || continue
            QuantumX.write_parameter(d, VIEW, signal_path(c), "OutputRate", Float64(rate))
            dev.tchanged = time()
        end
        for c in cs
            old[c] < rate || continue
            QuantumX.write_parameter(d, VIEW, signal_path(c), "OutputRate", Float64(rate))
            dev.tchanged = time()
        end
    end
    rates = [_rate(dev.devices[k], c) for (k, c) in phys]
    if !all(==(rates[1]), rates)
        bad = join(("$(dev.devices[k].ip)/$c: $r Hz" for ((k, c), r) in zip(phys, rates)), ", ")
        error("the connectors do not reach a common output rate for $rate Hz ($bad); " *
              "a lowpass filter may limit the rate, or connector 1 of a module (not selected) " *
              "may be below the requested rate")
    end
    rates[1] != rate && @warn "output rate $(rates[1]) Hz instead of $rate Hz"
    return rates[1]
end

# ------------------------------------------------------------------ acquisition

# bytes per signal and block: ~1 s of Float32 values, at most MAX_BYTES_PER_MODULE per module.
# Block requests near the 2 MB limit rebooted MX840 modules (8 × 19200 Hz × 4 s ≈ 2.5 MB).
_blocksize(rate, nsig) = min(max(10000, ceil(Int, 4rate)), fld(MAX_BYTES_PER_MODULE, nsig) - QuantumX.DAQ_HEADER_SIZE)

# samples to drop at the start of each channel so that all start at the latest first sample
function _skips(tfirst::AbstractVector{<:Integer}, rate)
    tstart = maximum(tfirst)
    return [round(Int, (Int64(tstart) - Int64(t)) / NTP * rate) for t in tfirst]
end

# number of aligned samples available
function _available(data, tfirst, rate)
    (isempty(tfirst) || any(iszero, tfirst)) && return 0
    skips = _skips(tfirst, rate)
    return max(0, minimum(length(v) - s for (v, s) in zip(data, skips)))
end

"""
    daqstart(dev::DaqQuantumX)

Start an acquisition and return immediately; the data are read by a background task.
Collect them with [`daqread`](@ref); [`daqstop`](@ref) ends the acquisition early.

All modules are subscribed with the same start time, the current time of the sync master.
"""
function DAQCore.daqstart(dev::DaqQuantumX)
    isreading(dev) && error("already reading")
    fhaskey(dev.config, "rate") || error("not configured: call daqconfigdev first")
    numchannels(dev) > 0 || error("no channels selected (daqaddinput)")
    tsk = dev.task
    cleartask!(tsk)
    subs, sigidx, trigger = _subscribe!(dev)
    tsk.isreading = true
    tsk.task = @async _acquire!(dev, subs, sigidx, trigger)
    return tsk.task
end

function _subscribe!(dev::DaqQuantumX)
    rate, nsamples = fparam(dev.config, "rate"), iparam(dev.config, "nsamples")
    phys, nch = dev.chans.physchans, numchannels(dev)
    dev.data = [sizehint!(Float32[], nsamples > 0 ? nsamples + 64 : 0) for _ in 1:nch]
    dev.tfirst = zeros(UInt64, nch)
    subs = QuantumX.Subscription[]
    sigidx = Vector{Int}[]            # channel indices of each subscription, by user signal id
    wait = RATE_SETTLE - (time() - dev.tchanged)
    wait > 0 && sleep(wait)           # the modules need time after a rate change (RATE_SETTLE)
    t0, trigger = QuantumX.module_time(dev.devices[dev.master])
    dev.task.time = now()             # wall clock at the common start time
    try
        for (k, d) in enumerate(dev.devices)
            idx = [i for i in 1:nch if phys[i][1] == k]
            isempty(idx) && continue
            cs = [phys[i][2] for i in idx]
            push!(subs, QuantumX.subscribe(d, signal_path.(cs); starttime = t0,
                                           blocksize = _blocksize(rate, length(cs))))
            push!(sigidx, idx)
        end
    catch
        _teardown(subs, trigger)
        rethrow()
    end
    dev.t0 = t0
    return subs, sigidx, trigger
end

function _teardown(subs, trigger)
    for sub in subs
        try
            QuantumX.unsubscribe(sub)
        catch e
            @warn "unsubscribe failed ($(sub.dev.ip))" exception = e
        end
    end
    try
        QuantumX.clear_trigger(trigger)
    catch e
        @warn "could not remove the start trigger" exception = e
    end
end

# Background loop: keep one block request pending per module, poll without blocking
# (timeout 0) and yield between polls, so the REPL and other tasks keep running.
function _acquire!(dev::DaqQuantumX, subs, sigidx, trigger)
    tsk = dev.task
    rate, nsamples = fparam(dev.config, "rate"), iparam(dev.config, "nsamples")
    t1 = time_ns()
    try
        while !tsk.stop
            progress = false
            for (s, sub) in enumerate(subs)
                sub.pending === nothing && QuantumX.request_block(sub)
                blocks = QuantumX.wait_block(sub; timeout_ms = 0)
                blocks === nothing && continue
                progress = true
                for b in blocks
                    isempty(b.values) && continue
                    i = sigidx[s][b.usersigid]
                    isempty(dev.data[i]) && (dev.tfirst[i] = b.header.TimeStamp)
                    append!(dev.data[i], b.values)
                end
            end
            if progress
                n = _available(dev.data, dev.tfirst, rate)
                tsk.nread = nsamples > 0 ? min(n, nsamples) : n
                settiming!(tsk, t1, time_ns(), tsk.nread)
                nsamples > 0 && n >= nsamples && break
            else
                sleep(0.005)
            end
        end
    finally
        _teardown(subs, trigger)
        tsk.isreading = false
        tsk.stop = false
    end
    return nothing
end

"""
    daqstop(dev::DaqQuantumX)

End a running acquisition; the data acquired so far remain available to [`daqread`](@ref).
"""
function DAQCore.daqstop(dev::DaqQuantumX)
    t = dev.task.task
    if isreading(dev)          # (an @async task may not have started running yet)
        dev.task.stop = true
        try
            wait(t)
        catch      # an error of the acquisition is reported by daqread
        end
    end
    return nothing
end

"""
    daqread(dev::DaqQuantumX) -> MeasData

Wait for the acquisition started by [`daqstart`](@ref) to finish and return the data
(`Matrix{Float32}`, one row per channel, invalid values as `NaN`). A continuous
acquisition (`time = 0`) is stopped first. The channels are aligned by their time stamps;
the start time is the wall clock time of the common start.
"""
function DAQCore.daqread(dev::DaqQuantumX)
    t = dev.task.task
    isreading(dev) || istaskdone(t) || error("no acquisition started (daqstart)")
    iparam(dev.config, "nsamples") == 0 && daqstop(dev)
    wait(t)                    # rethrows an error of the acquisition
    return _measdata(dev)
end

"""
    daqacquire(dev::DaqQuantumX) -> MeasData

Acquire for the configured time and return the data (`daqstart` + `daqread`).
"""
function DAQCore.daqacquire(dev::DaqQuantumX)
    iparam(dev.config, "nsamples") > 0 ||
        error("daqacquire needs a finite time (daqconfigdev(dev; time > 0)); use daqstart/daqstop/daqread")
    daqstart(dev)
    return daqread(dev)
end

"""
    daqpeek(dev::DaqQuantumX, first::Integer) -> Matrix{Float32}
    daqpeek(dev::DaqQuantumX) -> Vector{Float32}

Look at the data of the current (or last) acquisition without disturbing it: the aligned
samples `first:samplesread(dev)` (channels × samples, empty if there are none yet), or the
latest sample of each channel (`NaN` before the first one). For live views, e.g.

```julia
daqstart(dev); k = 1
while isreading(dev)
    X = daqpeek(dev, k); k += size(X, 2)    # new samples only
    sleep(0.1)
end
```
"""
function DAQCore.daqpeek(dev::DaqQuantumX, first::Integer)
    first >= 1 || throw(ArgumentError("first sample must be ≥ 1, got $first"))
    nch, n = numchannels(dev), samplesread(dev)
    m = max(0, n - first + 1)
    X = Matrix{Float32}(undef, nch, m)
    m == 0 && return X
    skips = _skips(dev.tfirst, fparam(dev.config, "rate"))
    for i in 1:nch
        X[i, :] .= view(dev.data[i], skips[i]+first:skips[i]+n)
    end
    return X
end
function DAQCore.daqpeek(dev::DaqQuantumX)
    n = samplesread(dev)
    return n == 0 ? fill(NaN32, numchannels(dev)) : vec(daqpeek(dev, n))
end

function _measdata(dev::DaqQuantumX)
    rate, nsamples = fparam(dev.config, "rate"), iparam(dev.config, "nsamples")
    nch = numchannels(dev)
    for i in 1:nch
        iszero(dev.tfirst[i]) && error("no data received for channel $(daqchannels(dev)[i])")
    end
    skips = _skips(dev.tfirst, rate)
    n = _available(dev.data, dev.tfirst, rate)
    nsamples > 0 && (n = min(n, nsamples))
    X = Matrix{Float32}(undef, nch, n)
    for i in 1:nch
        X[i, :] .= view(dev.data[i], skips[i]+1:skips[i]+n)
    end
    sampling = DaqSamplingRate(rate, n, dev.task.time)
    return MeasData(devname(dev), devtype(dev), sampling, X, dev.chans, copy(dev.units))
end

include("server.jl")

end # module
