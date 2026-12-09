#include <assert.h>
#include <stdint.h>

#include "swd/pioc_swd_protocol.hpp"

int main()
{
    for (uint8_t request = 0; request < 16; ++request)
    {
        const uint8_t frame = PiocSwdProtocol::requestFrame(request);
        assert((frame & 0x01u) != 0); // start
        assert(((frame >> 1u) & 0x0fu) == request);
        assert((frame & 0x40u) == 0); // stop
        assert((frame & 0x80u) != 0); // park
        assert(((frame >> 5u) & 1u) == PiocSwdProtocol::parity4(request));
    }

    // DP IDCODE read: request nibble 0b0010, frame = 1 0 1 0 0 1 0 1.
    assert(PiocSwdProtocol::requestFrame(0x02) == 0xa5);

    // AP DRW read: APnDP=1, RnW=1, A2=A3=1.
    assert(PiocSwdProtocol::requestFrame(0x0f) == 0x9f);

    assert(PiocSwdProtocol::parity32(0x00000000u) == 0);
    assert(PiocSwdProtocol::parity32(0x00000001u) == 1);
    assert(PiocSwdProtocol::parity32(0x410fd214u) == 0);
    assert(PiocSwdProtocol::parity32(0xffffffffu) == 0);

    assert(PiocSwdProtocol::validAck(1));
    assert(PiocSwdProtocol::validAck(2));
    assert(PiocSwdProtocol::validAck(4));
    assert(PiocSwdProtocol::validAck(7));
    assert(!PiocSwdProtocol::validAck(0));
    assert(!PiocSwdProtocol::validAck(3));
    assert(!PiocSwdProtocol::validAck(5));
    assert(!PiocSwdProtocol::validAck(6));

    // Clock divider & fast-path selection invariants: actual SWCLK must never
    // exceed the requested frequency for any representable speed >= 31.2 kHz.
    assert(!PiocSwdProtocol::useFastMode(3999999u));
    assert(PiocSwdProtocol::useFastMode(4000000u));
    assert(PiocSwdProtocol::useFastMode(10000000u));
    assert(PiocSwdProtocol::computeHalfDelay(0u) == 6u);
    assert(PiocSwdProtocol::computeHalfDelay(1000000u) == 6u);
    assert(PiocSwdProtocol::computeHalfDelay(2000000u) == 2u);
    assert(PiocSwdProtocol::computeHalfDelay(3000000u) == 1u);
    assert(PiocSwdProtocol::computeHalfDelay(10000u) == 255u);

    constexpr uint32_t kTestClocks[] = {
        31200u, 50000u, 100000u, 250000u, 400000u, 500000u,
        1000000u, 1500000u, 2000000u, 2500000u, 3000000u, 3999999u,
    };
    for (uint32_t requested : kTestClocks)
    {
        assert(!PiocSwdProtocol::useFastMode(requested));
        const uint8_t d = PiocSwdProtocol::computeHalfDelay(requested);
        assert(d >= 1u);
        const uint32_t readCycles =
            PiocSwdProtocol::kVariableReadBaseCycles +
            static_cast<uint32_t>(d) * PiocSwdProtocol::kVariableCyclesPerDelay;
        const uint32_t writeCycles =
            PiocSwdProtocol::kVariableWriteBaseCycles +
            static_cast<uint32_t>(d) * PiocSwdProtocol::kVariableCyclesPerDelay;
        assert(PiocSwdProtocol::kPiocClockHz / readCycles <= requested);
        assert(PiocSwdProtocol::kPiocClockHz / writeCycles <= requested);
    }
    return 0;
}
