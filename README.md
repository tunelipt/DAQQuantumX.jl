# DAQQuantumX.jl

[DAQCore](https://github.com/tunelipt/DAQCore.jl) interface to HBM QuantumX data acquisition
modules, built on [QuantumX.jl](https://github.com/tunelipt/QuantumX.jl).

A `DaqQuantumX` device acquires selected connectors of one or more QuantumX modules at a common
output rate. Several modules start together and their data are aligned by time stamp.
Sensors, scaling and filters are configured elsewhere (e.g. QuantumX.jl's
`examples/configure.jl` or HBM's catman/QuantumX Assistant); this package only sets the output rate.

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

# connect the modules; all connectors in analog input mode are selected
dev = DaqQuantumX("strain", ["192.168.0.219", "192.168.0.217", "192.168.0.218"])

# optional: choose connectors (one list per module, in order) and channel names
daqaddinput(dev, [1:8, [1], 1:7])
daqaddinput(dev, "192.168.0.219" => 1:2, "192.168.0.218" => [3]; names = ["u1", "u2", "force"])

daqconfigdev(dev; rate = 2400, time = 10)   # output rate in Hz, duration in s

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

## Behaviour

* **Output rate.** `daqconfigdev` writes the rate to every selected connector and reads it back.
  The module rounds a rate up to a supported value, and a low lowpass cutoff limits it (e.g. a 5 Hz
  Bessel filter allows 2400 Hz, not 19200 Hz); the actual rate is used (with a warning), and an error
  is thrown if the connectors end up at different rates. Rates are not restored afterwards.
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
