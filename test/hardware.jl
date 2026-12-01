# Hardware tests (included by runtests.jl when ENV["QUANTUMX_TEST_IPS"] is set).

@testset "hardware" begin
    ips = String.(strip.(split(ENV["QUANTUMX_TEST_IPS"], ',')))
    dev = DaqQuantumX("test", ips)
    try
        @test devname(dev) == "test"
        @test devtype(dev) == "QuantumX"
        @test length(dev.devices) == length(ips)
        @test numchannels(dev) > 0
        @test length(daqunits(dev)) == numchannels(dev)
        nch = numchannels(dev)

        # synchronous
        daqconfigdev(dev; rate = 600, time = 2)
        @test fparam(dev.config, "rate") == 600
        @test iparam(dev.config, "nsamples") == 1200
        X = daqacquire(dev)
        @test size(X.data) == (nch, 1200)
        @test samplingrate(X) == 600
        @test daqchannels(X) == daqchannels(dev)
        @test !isreading(dev)

        # asynchronous with progress
        daqstart(dev)
        @test isreading(dev)
        seen = Int[]
        while isreading(dev)
            push!(seen, samplesread(dev)); sleep(0.2)
        end
        X = daqread(dev)
        @test size(X.data) == (nch, 1200)
        @test issorted(seen)

        # continuous until daqstop
        daqconfigdev(dev; rate = 600, time = 0)
        daqstart(dev); sleep(2); daqstop(dev)
        X = daqread(dev)
        @test size(X.data, 1) == nch
        @test 600 <= size(X.data, 2) <= 3000

        # selection: first connector of each module, with names
        conns = [[first(c for (m, c) in dev.chans.physchans if m == k)] for k in eachindex(dev.devices)]
        daqaddinput(dev, conns; names = ["ch$k" for k in eachindex(conns)])
        @test daqchannels(dev) == ["ch$k" for k in eachindex(conns)]
        daqconfig(dev; rate = 50, nsamples = 25)
        X = daqacquire(dev)
        @test size(X.data) == (length(conns), 25)
        @test_throws ArgumentError daqaddinput(dev, [Int[] for _ in dev.devices])
    finally
        try
            daqaddinput(dev)
            daqconfigdev(dev; rate = 50, time = 1)
        catch e
            @warn "could not set the rates back to 50 Hz" exception = e
        end
        close(dev)
    end
end
