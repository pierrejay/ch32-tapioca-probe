#pragma once

#include <stdint.h>

namespace PiocSwdProtocol
{
constexpr uint8_t parity4(uint8_t value)
{
    value &= 0x0f;
    value ^= value >> 2;
    value ^= value >> 1;
    return value & 1u;
}

// Wire byte, least-significant bit first:
// start, APnDP, RnW, A2, A3, request parity, stop, park.
constexpr uint8_t requestFrame(uint8_t request)
{
    return (uint8_t)(0x81u | ((request & 0x0fu) << 1u) | (parity4(request) << 5u));
}

constexpr uint8_t parity32(uint32_t value)
{
    value ^= value >> 16;
    value ^= value >> 8;
    value ^= value >> 4;
    value &= 0x0f;
    return (uint8_t)((0x6996u >> value) & 1u);
}

constexpr bool validAck(uint8_t ack)
{
    // 0b111 is the wire-level "no target response" value. CMSIS-DAP
    // distinguishes it from bit 3, which reports a protocol error.
    return ack == 1u || ack == 2u || ack == 4u || ack == 7u;
}

// PIOC SWD clock math at 48 MHz:
//   - Fast unrolled path: 12 cycles/bit (6 low, 6 high) = exact 4.00 MHz.
//   - Variable HALF loop (d in 1..255):
//       CALL HALF + HALF = 3*d + 5 cycles
//       SAMPLE8_LSB      = 6*d + 13 cycles/bit (fastest variable loop)
//       DRIVE8_LSB       = 6*d + 16 cycles/bit
// Round HALF_DELAY upward against SAMPLE8_LSB so actual SWCLK never exceeds
// the CMSIS-DAP DAP_SWJ_Clock request on either reads or writes.
constexpr uint32_t kPiocClockHz = 48000000u;
constexpr uint32_t kFastBitCycles = 12u;
constexpr uint32_t kFastClockHz = kPiocClockHz / kFastBitCycles; // 4,000,000 Hz
constexpr uint32_t kVariableReadBaseCycles = 13u;
constexpr uint32_t kVariableWriteBaseCycles = 16u;
constexpr uint32_t kVariableCyclesPerDelay = 6u;

constexpr bool useFastMode(uint32_t frequencyHz)
{
    return frequencyHz >= kFastClockHz;
}

constexpr uint8_t computeHalfDelay(uint32_t frequencyHz)
{
    if (frequencyHz == 0) return 6u; // <= 1.0 MHz default
    const uint32_t minBitCycles = (kPiocClockHz + frequencyHz - 1u) / frequencyHz;
    if (minBitCycles <= kVariableReadBaseCycles + kVariableCyclesPerDelay)
        return 1u;
    const uint32_t delay =
        (minBitCycles - kVariableReadBaseCycles + kVariableCyclesPerDelay - 1u) /
        kVariableCyclesPerDelay;
    return delay > 255u ? 255u : static_cast<uint8_t>(delay);
}
}
