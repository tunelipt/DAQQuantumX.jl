# Offline tests. Hardware tests run when ENV["QUANTUMX_TEST_IPS"] lists modules, e.g.
#   QUANTUMX_TEST_IPS=192.168.0.219,192.168.0.217 julia +release~x86 --project=. test/runtests.jl
# The hardware tests change the output rate of the connectors and set it to 50 Hz at the end.

using Test
using DAQQuantumX, DAQCore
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

    if haskey(ENV, "QUANTUMX_TEST_IPS") && !isempty(ENV["QUANTUMX_TEST_IPS"])
        include("hardware.jl")
    end
end
