# Offline tests. Hardware tests run when ENV["QUANTUMX_TEST_IPS"] lists modules, e.g.
#   QUANTUMX_TEST_IPS=192.168.0.219,192.168.0.217 julia +release~x86 --project=. test/runtests.jl
# The hardware tests change the output rate of the connectors and set it to 50 Hz at the end.

using Test
using DAQQuantumX, DAQCore, Sockets
const D = DAQQuantumX

@testset "DAQQuantumX" begin
    @testset "alignment" begin
        T = round(UInt64, 1000 * D.NTP)                  # 1000 s on the module clock
        @test D._skips(UInt64[T, T, T], 100.0) == [0, 0, 0]
        # second channel started 2 samples (20 ms at 100 Hz) earlier
        t2 = T - round(UInt64, 0.02 * D.NTP)
        @test D._skips([T, t2], 100.0) == [0, 2]
        @test D._available([zeros(Float32, 10), zeros(Float32, 15)], [T, t2], 100.0) == 10
        @test D._available([zeros(Float32, 10), zeros(Float32, 5)], [T, t2], 100.0) == 3
        @test D._available([zeros(Float32, 10), Float32[]], [T, UInt64(0)], 100.0) == 0
    end

    @testset "block size" begin
        @test D._blocksize(50, 8) == 10000                              # minimum, as HBM's demo
        @test D._blocksize(2400, 8) == 10000
        @test D._blocksize(19200, 2) == 4 * 19200                       # ~1 s of Float32
        bs = D._blocksize(19200, 8)
        @test 8 * (bs + 24) <= D.MAX_BYTES_PER_MODULE                   # ≤ 1 MB per module
        @test 24 * (D._blocksize(19200, 24) + 24) <= D.MAX_BYTES_PER_MODULE
    end

    @testset "channel selection" begin
        # device without modules (fields only), three channels on module 1
        dev = DaqQuantumX("x", "QuantumX", D.QXDevice[], 1,
                          DaqChannels(["a", "b", "c"], [(1, 1), (1, 2), (1, 5)]), ["V", "V", "V"],
                          DaqConfig(), DaqTask(), Vector{Float32}[], UInt64[], 0, 0.0)
        @test D._chanindices(dev, nothing) == [1, 2, 3]
        @test D._chanindices(dev, "c") == [3]
        @test D._chanindices(dev, ["b", 1, "b"]) == [2, 1]
        @test D._chanindices(dev, 2:3) == [2, 3]
        @test_throws ArgumentError D._chanindices(dev, "d")
        @test_throws ArgumentError D._chanindices(dev, 4)
        @test set_filter === D.QuantumX.set_filter                     # one function, no name clash
        @test set_sensor === D.QuantumX.set_sensor
        @test set_zero === D.QuantumX.set_zero
        @test set_led_mode === D.QuantumX.set_led_mode
        @test flash_led === D.QuantumX.flash_led
        @test_throws ArgumentError set_led_mode(dev, :purple)            # checked before any module call
        @test_throws ArgumentError set_led_mode(dev, "d", :green)
        @test_throws ArgumentError flash_led(dev; color = :normal)

        # daqpeek: aligned samples; channel 2 started one sample (0.1 s at 10 Hz) earlier
        @test size(daqpeek(dev, 1)) == (3, 0) && all(isnan, daqpeek(dev))
        D.fparam!(dev.config, "rate", 10.0)
        t = UInt64(1000) << 32
        dev.tfirst = [t, t - UInt64(2)^32 ÷ 10, t]
        dev.data = [Float32[1, 2, 3, 4, 5], Float32[0, 1, 2, 3, 4, 5], Float32[11, 12, 13, 14]]
        dev.task.nread = 4
        @test daqpeek(dev, 1) == Float32[1 2 3 4; 1 2 3 4; 11 12 13 14]
        @test daqpeek(dev, 3) == Float32[3 4; 3 4; 13 14]
        @test size(daqpeek(dev, 5)) == (3, 0)
        @test daqpeek(dev) == Float32[4, 4, 14]
        @test_throws ArgumentError daqpeek(dev, 0)
    end

    @testset "channel_info from XML" begin
        # channel XML as read from MX840 connectors (2026-12-07), signal part varied
        head = """<?xml version="1.0" encoding="UTF-8"?>"""
        ident = "<Identification><SensorId></SensorId><SensorName></SensorName><ManuName></ManuName><SerialNumber></SerialNumber><TypeName></TypeName><CalDate></CalDate><CalInitials></CalInitials><CalPeriod>0</CalPeriod><Location></Location><UserDefId></UserDefId></Identification>"
        teds = "<TedsOptions><UseTeds>2</UseTeds><ParseTeds>0</ParseTeds><BinData></BinData></TedsOptions><Supply>0.000000</Supply>"
        chan(sensor, signal, offset, name) = head * "<AnalogInChannel><Sensor>$ident$sensor</Sensor>$signal" *
            "<ZeroOffset><Target>0.000000</Target><Offset>$offset</Offset></ZeroOffset><ChannelName>$name</ChannelName></AnalogInChannel>"
        off(unit) = """<SyncSignal address="1"><SignalName></SignalName><OutputRate>19200.000000</OutputRate><FilterType choice="Off"><Off></Off></FilterType><Decimals>4</Decimals><OutputUnit>$unit</OutputUnit><OutputUnitUsr></OutputUnitUsr><IsoTransmit>0</IsoTransmit></SyncSignal>"""
        lowpass = """<SyncSignal address="1"><OutputRate>600.000000</OutputRate><FilterType choice="Lowpass"><Lowpass><FiltCharact>2</FiltCharact><FiltFreq>10.000000</FiltFreq></Lowpass></FilterType><Decimals>4</Decimals><OutputUnit>1100</OutputUnit></SyncSignal>"""
        bridge = """<Sensortype choice="Bridge"><Bridge><MaxElectrical>5.000000</MaxElectrical><ExciteAmpl>2.500000</ExciteAmpl><ExciteFreq>0</ExciteFreq><Wiring>6</Wiring><BridgeType>4</BridgeType></Bridge></Sensortype>$teds<Scaling><Scalingtype choice="ZeroSpan"><ZeroSpan><ElecZero>0.000000</ElecZero><ElecSpan>2.000000</ElecSpan><PhysSpan>10.000000</PhysSpan></ZeroSpan></Scalingtype></Scaling><PhysUnit>400</PhysUnit><PhysUnitUsr></PhysUnitUsr>"""
        x = D._xml_info(chan(bridge, off(400), "0.265718", "MX840_0_CH 8"))
        @test x["label"] == "MX840_0_CH 8" && x["unit"] == "kg" && x["rate"] == 19200 && x["zero"] == 0.265718
        @test x["sensor"] == Dict{String,Any}("type" => "bridge", "range" => 5.0, "unit" => "kg", "excitation" => 2.5,
                                              "bridge" => "full", "wiring" => 6, "scaling" => "zerospan",
                                              "scale" => [[0.0, 0.0], [2.0, 10.0]])
        @test x["filter"] == Dict{String,Any}("type" => "off")
        gain = """<Sensortype choice="Voltage"><Voltage><MaxElectrical>10.200000</MaxElectrical></Voltage></Sensortype>$teds<Scaling><Scalingtype choice="Gain"><Gain><m>2.000000</m><b>0.500000</b></Gain></Scalingtype></Scaling><PhysUnit>1100</PhysUnit><PhysUnitUsr>V</PhysUnitUsr>"""
        x = D._xml_info(chan(gain, lowpass, "0.000000", ""))
        @test x["sensor"] == Dict{String,Any}("type" => "voltage", "range" => 10.2, "unit" => "V", "scaling" => "gain",
                                              "m" => 2.0, "b" => 0.5)
        @test x["filter"] == Dict{String,Any}("type" => "lowpass", "characteristic" => "butterworth", "freq" => 10.0)
        @test x["rate"] == 600 && x["zero"] == 0 && x["unit"] == "V"
        pt = """<Sensortype choice="Pt"><Pt><PtType>1</PtType><Wiring>4</Wiring></Pt></Sensortype>$teds<Scaling><Scalingtype choice="Internal"><Internal></Internal></Scalingtype></Scaling><PhysUnit>701</PhysUnit><PhysUnitUsr></PhysUnitUsr>"""
        x = D._xml_info(chan(pt, off(701), "0.000000", ""))
        @test x["sensor"] == Dict{String,Any}("type" => "pt", "pt" => 100, "wiring" => 4, "unit" => "°C", "scaling" => "internal")
        # plain values only: the server can send it
        io = IOBuffer(); D.Server.writemsg(io, x); seekstart(io)
        @test D.Server.readmsg(io) == x
    end

    @testset "daqinfo (no modules)" begin
        dev = DaqQuantumX("x", "QuantumX", D.QXDevice[], 1, DaqChannels(String[], Tuple{Int,Int}[]), String[],
                          DaqConfig(), DaqTask(), Vector{Float32}[], UInt64[], 0, 0.0)
        x = daqinfo(dev)
        @test x == Dict{String,Any}("name" => "x", "devtype" => "QuantumX", "modules" => Dict{String,Any}[],
                                    "channels" => Dict{String,Any}[])
        D.fparam!(dev.config, "rate", 600.0); D.fparam!(dev.config, "time", 2.0); D.iparam!(dev.config, "nsamples", 1200)
        x = daqinfo(dev)
        @test x["rate"] == 600 && x["time"] == 2 && x["nsamples"] == 1200
        io = IOBuffer(); D.Server.writemsg(io, x); seekstart(io)
        @test D.Server.readmsg(io) == x
    end

    @testset "server (no modules)" begin
        S = D.Server
        # plain values: enums become symbols (invalid ones numbers), C strings strings
        Q = D.QuantumX
        # (ParseSensor keeps fields absent from the XML from the previous parse: use a full sensor)
        s = S._plain(Q.parse_xml(Q.stSensor, """<?xml version="1.0" encoding="UTF-8"?><Sensor><Sensortype choice="Bridge"><Bridge><MaxElectrical>5.000000</MaxElectrical><ExciteAmpl>2.500000</ExciteAmpl><ExciteFreq>0</ExciteFreq><Wiring>6</Wiring><BridgeType>4</BridgeType></Bridge></Sensortype><Supply>0.000000</Supply><Scaling><Scalingtype choice="ZeroSpan"><ZeroSpan><ElecZero>0.000000</ElecZero><ElecSpan>2.000000</ElecSpan><PhysSpan>10.000000</PhysSpan></ZeroSpan></Scalingtype></Scaling><PhysUnit>400</PhysUnit><PhysUnitUsr></PhysUnitUsr></Sensor>"""))
        @test s isa NamedTuple && s.Type === :BRIDGESENSOR && s.Bridge.BridgeType === :BRIDGETYPE_FULL && s.PhysUnitUsr == ""
        @test S._plain(reinterpret(Q.LibQX.BridgeType, Int32(0))) === Int64(0)      # invalid enum value
        io = IOBuffer(); S.writemsg(io, (:ok, s, Tuple{Int64,String}[])); seekstart(io)
        @test S.readmsg(io)[2] == s

        # sessions over a real socket: handshake, token, errors without modules
        function session(token, hello)
            srv = listen(ip"127.0.0.1", 0)
            port = Int(getsockname(srv)[2])
            c = connect(port)
            sock = accept(srv)
            t = @async S._session(sock, S.Session(99, "test", nothing, Tuple{Int64,String}[]), token)
            S.writemsg(c, (:hello, hello, (;)))
            r = S.readmsg(c)
            return c, r, t, srv
        end
        c, r, t, srv = session(nothing, (S.PROTOCOL_VERSION, nothing))
        @test r[1] === :ok && r[2].protocol == S.PROTOCOL_VERSION && r[2].session == 99
        req(op, args...; kw...) = (S.writemsg(c, (op, args, values(kw))); S.readmsg(c))
        @test req(:ping) == (:ok, :pong, Tuple{Int64,String}[])
        r = req(:daqstart); @test r[1] === :error && occursin("no modules connected", r[2])
        r = req(:rm, "-rf"); @test r[1] === :error && occursin("unknown operation", r[2])
        # discovery needs no modules (scan_network takes ~3 s: only the function is checked)
        r = req(:net_adapters); @test r[1] === :ok && startswith(r[2], "<?xml")
        r = req(:scan_firewire); @test r[1] === :ok && r[2] isa Vector
        @test S.SERVEROPS[:scan_network] === S._scan_network
        @test scan_network === D.QuantumX.scan_network && net_adapters === D.QuantumX.net_adapters &&
              scan_firewire === D.QuantumX.scan_firewire
        @test req(:close)[1] === :ok
        close(c); wait(t); close(srv)

        c, r, t, srv = session(nothing, (S.PROTOCOL_VERSION + 1, nothing))
        @test r[1] === :error && occursin("protocol version", r[2])
        wait(t); close(c); close(srv)
        c, r, t, srv = session("s3cret", (S.PROTOCOL_VERSION, "wrong"))
        @test r[1] === :error && occursin("token", r[2])
        wait(t); close(c); close(srv)
        c, r, t, srv = session("s3cret", (S.PROTOCOL_VERSION, "s3cret"))
        @test r[1] === :ok
        close(c); wait(t); close(srv)
    end

    if haskey(ENV, "QUANTUMX_TEST_IPS") && !isempty(ENV["QUANTUMX_TEST_IPS"])
        include("hardware.jl")
    end
end
