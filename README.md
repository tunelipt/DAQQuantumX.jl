# DAQQuantumX.jl

[DAQCore](https://github.com/tunelipt/DAQCore.jl) interface to HBM QuantumX data acquisition
modules, built on [QuantumX.jl](https://github.com/tunelipt/QuantumX.jl).

A `DaqQuantumX` device acquires selected connectors of one or more QuantumX modules at a common
output rate. Several modules start together and their data are aligned by time stamp.
The output rate, filters, sensors and zero of the selected channels can be set from here
(`daqconfigdev`, `set_filter`, `set_sensor`, `set_zero`), and their connector LEDs blinked
(`flash_led`, `set_led_mode`); other settings with QuantumX.jl or HBM's catman/QuantumX Assistant.

With the included server (`quantumx-server`, see [Server](#server-64-bit-julia-and-other-computers)),
the same device can be used from 64-bit Julia or other computers through
[DAQQuantumXClient.jl](https://github.com/tunelipt/DAQQuantumXClient.jl).

## Requirements

Same as QuantumX.jl: Windows, **32-bit Julia** (`julia +release~x86`; QuantumX.jl ships its
wrapper prebuilt for Julia 1.10 and 1.13), and the HBM runtime DLLs `HBM_QX_Framework.dll`
(SDK version 1.4.0.1) and `pthreadVC2.dll`, which are not included (HBM license): put their folder
on `PATH` or set `QUANTUMX_SDK_DIR`.

The `[sources]` section of `Project.toml` takes QuantumX.jl and DAQCore from GitHub (neither is
registered):

```
julia +release~x86 --project=. -e "using Pkg; Pkg.instantiate()"
```

To work on QuantumX.jl at the same time, use a local checkout instead:
`Pkg.develop(path = "../QuantumX.jl")`.

## Usage

```julia
using DAQQuantumX, DAQCore

# find the modules (reexported from QuantumX): (uuid, ip, port, name, type) of each
scan_network()               # Ethernet, all adapters (~3 s); net_adapters() lists them as XML
scan_firewire()

# connect the modules; all connectors in analog input mode are selected
dev = DaqQuantumX("strain", ["192.168.0.219", "192.168.0.217", "192.168.0.218"])

# optional: choose connectors (one list per module, in order) and channel names
daqaddinput(dev, [1:8, [1], 1:7])
daqaddinput(dev, "192.168.0.219" => 1:2, "192.168.0.218" => [3]; names = ["u1", "u2", "force"])

daqconfigdev(dev; rate = 2400, time = 10)   # output rate in Hz, duration in s

# filters of all channels, or of channels given by name/number (QuantumX's `set_filter`)
set_filter(dev; characteristic = :butterworth, freq = 500)
set_filter(dev, ["u1", "u2"]; type = :off)

# sensors likewise (QuantumX's `set_sensor`); the channel units follow
set_sensor(dev, "force"; scale = (0 => 0, 2 => 500), unit = "N")
set_sensor(dev, ["u1", "u2"]; type = :voltage, range = 10)

# configuration as read from the modules: one Dict{String,Any} per channel
module_info(dev)             # ip, sync master, SyncStatus, analog connectors of each module
info = channel_info(dev)     # e.g. info[1]["sensor"]["type"], info[1]["filter"]["freq"]
channel_info(dev, "force")   # one channel: a Dict
daqinfo(dev)                 # Dict: name, rate, time, nsamples, modules, channels (all channel_info)

# zero (tare) all channels or selected ones; returns the stored offsets
set_zero(dev)
set_zero(dev, ["force"]; target = 9.81)

# find the connectors: blink their LEDs (all channels or selected ones)
flash_led(dev, "force"; color = :red, duration = 10)
set_led_mode(dev, ["u1", "u2"], :orange); set_led_mode(dev, :normal)

X = daqacquire(dev)          # blocks; MeasData with a channels × samples Matrix{Float32}
X["u1"], samplingrate(X), daqtime(X), daqunits(dev)

daqstart(dev)                # background acquisition
samplesread(dev), isreading(dev)
X = daqread(dev)             # waits for the end

daqconfigdev(dev; rate = 600, time = 0)   # continuous …
daqstart(dev); sleep(5); daqstop(dev)     # … until daqstop
X = daqread(dev)

close(dev)                   # disconnect
```

The generic `daqconfig(dev; rate or dt, time or nsamples)` works too.
`daqpeek(dev, k)` returns the samples `k:samplesread(dev)` while an acquisition runs (and after
it), `daqpeek(dev)` the latest sample of each channel.

## Anti-aliasing

The modules reduce their samples to the output rate **without** an anti-aliasing filter: they
drop samples, so a 30 Hz sine acquired at 25 Hz appears as a 5 Hz sine at full amplitude. The
connector's own filter is the only protection; for anti-aliasing alone use a **lowpass** (not
`:highpass`, which removes the DC part, nor `:off`) with its cutoff well below half the output rate,
the same on all channels:

```julia
daqconfigdev(dev; rate = 600, time = 10)
set_filter(dev; type = :lowpass, characteristic = :butterworth, freq = 120)   # ≈ rate/5
channel_info(dev)            # "rate" and "filter" of each channel as the module took them
```

* **Characteristic.** Butterworth cuts off more sharply and is the better anti-aliasing filter.
  Bessel keeps the signal's shape (no overshoot, constant delay) but rolls off slowly and needs a
  lower cutoff. Measured at 25 Hz output rate, the alias (at 10 Hz) of a 60 Hz mains hum:

  | lowpass                       | alias amplitude    |
  |-------------------------------|--------------------|
  | Bessel 2000 Hz (≈ no filter)  | 0.284 V            |
  | Bessel 10 Hz                  | 0.0076 V (−31 dB)  |
  | Butterworth 10 Hz             | 0.0004 V (−57 dB)  |
  | Butterworth 5 Hz              | not visible        |

* **Cutoff.** As a rule of thumb about rate/4 to rate/5 for Butterworth and rate/10 for Bessel. The
  filter order is not known, so the suppression just above half the output rate was not measured:
  if your disturbances are known, check their alias in a test acquisition.
* **Rate and cutoff.** A very low cutoff limits the output rate (0.5 Hz: at most 300 Hz). The order
  of the calls does not matter: `set_filter` writes the rate requested in `daqconfigdev` again and
  updates the configuration to the actual rate (with a warning); raising the cutoff later brings the
  requested rate back.
* **Same filter on all channels.** Filters delay the signal (5 Hz Bessel: ≈ 39 ms) and the time
  stamps are not corrected, so channels compared in time need identical filters —
  `set_filter(dev; …)` without channels sets them all.

## Live view

GLMakie does not work in 32-bit Julia (its OpenGL calls use the wrong calling convention there and
crash). [`examples/live`](examples/live) therefore streams the data from the acquiring 32-bit Julia
over TCP to a viewer in a 64-bit Julia:

```julia
# 32-bit Julia, next to the acquisition
include("examples/live/LiveStream.jl"); using .LiveStream
live = LiveServer(dev)            # port 5555; every acquisition of dev is streamed
daqconfigdev(dev; rate = 600, time = 0); daqstart(dev)
...
close(live)
```

```
# 64-bit Julia (once: julia --project=examples/live -e "using Pkg; Pkg.instantiate()")
julia --project=examples/live examples/live/viewer.jl --window 10 --channels u1,force
```

The viewer shows the last `--window` seconds of each channel (min/max decimated to `--points`
per channel), follows new acquisitions and reconnects by itself, so either side can be started
first and the viewer closed and started again at any time. The server only reads the data
(`daqpeek`), in a task between the acquisition's polls; a viewer that connects during an acquisition
first gets the last 10 s (`backlog`).

## Server: 64-bit Julia and other computers

`DAQQuantumX.Server` serves `DaqQuantumX` devices over TCP to
[DAQQuantumXClient.jl](https://github.com/tunelipt/DAQQuantumXClient.jl), which runs in any Julia
(e.g. 64-bit, where GLMakie works) and needs no HBM software. Install it as an app with the 32-bit
Julia and start it in a terminal:

```
julia +release~x86 -e "using Pkg; Pkg.Apps.add(url = \"https://github.com/tunelipt/DAQQuantumX.jl\")"
quantumx-server                       # ~/.julia/bin must be on PATH; --help for options
```

or without installing: `julia +release~x86 --project=. -m DAQQuantumX.Server`, or
`DAQQuantumX.Server.serve()` in a session. On the client side:

```julia
using DAQQuantumXClient
dev = DaqQuantumXClient("strain", ["192.168.0.219", "192.168.0.217"])
daqconfigdev(dev; rate = 2400, time = 10); X = daqacquire(dev)
```

* Each connection is a session with its own device; a module can be used by one session at a
  time. When a client disconnects, its acquisition is stopped and its modules are disconnected.
* `scan_network`, `scan_firewire` and `net_adapters` need no device (the client can call them
  without connecting modules); they run on the server's computer. `scan_network` is refused while
  an acquisition is running: it blocks the server for ~3 s.
* Warnings logged during a request (or during an acquisition it started) are sent to the client.
* Only clients on the same computer can connect (`127.0.0.1:5600`) unless the server is started
  with `--host 0.0.0.0`; then give `--token <secret>` (or `QUANTUMX_SERVER_TOKEN`), which clients
  must present. The connection is not encrypted.
* The protocol ([src/protocol.jl](src/protocol.jl), the same file in the client) encodes plain
  values only (no Julia serialization), and the server runs a fixed list of operations.

## Behaviour

* **Output rate.** `daqconfigdev` writes the rate to every selected connector and reads it back.
  The module rounds a rate up to a supported value, and a low lowpass cutoff limits it (e.g. a 5 Hz
  Bessel filter allows 2400 Hz, not 19200 Hz); the actual rate is used (with a warning), and an error
  is thrown if the connectors end up at different rates. Rates are not restored afterwards.
  After a rate change, `daqstart` waits until 2 s have passed: started right after a rate was
  lowered, a module rejected the start time (`ERR_DAQ_TRIGTIME`) or rebooted.
* **Anti-aliasing.** The modules do not filter when they reduce to the output rate; the
  connector's lowpass is the only protection, see [Anti-aliasing](#anti-aliasing).
* **Synchronization.** With several modules, one must be the sync master (`SyncStatus` SYNCMASTER,
  e.g. FireWire) and the others slaves; otherwise a warning is printed and the data are only roughly
  aligned. All modules are subscribed with the master's current time as start time, and the channels
  are aligned by the time stamp of their first sample.
* **Data.** Values are `Float32` as delivered by the modules; invalid values (open input, overflow)
  are `NaN`. `daqtime(X)` is the computer's clock at the start (the module clocks count from power-on).
* **Background reading.** `daqstart` keeps one block request per module pending and polls it with an
  `@async` task (no threads needed), so the REPL stays responsive. Blocks hold about 1 s of data, at
  most 1 MB per module (larger requests have rebooted modules).
* Starting and stopping takes a few seconds (start trigger, subscriptions, and 0.1 s pauses that work
  around a teardown race in the HBM DLL).

## Tests

```
julia +release~x86 --project=. test/runtests.jl                                     # offline
QUANTUMX_TEST_IPS=192.168.0.219,192.168.0.217 julia +release~x86 --project=. test/runtests.jl
```

The hardware tests change the output rates and set the connectors to 50 Hz at the end.
