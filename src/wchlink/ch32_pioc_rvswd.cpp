#include "ch32_pioc_rvswd.hpp"

#include "hal/ch32_gpio.hpp"
#include "rvswd_frame.hpp"
#include "time.hpp"

extern "C" {
#include <string.h>
}

using WchLink::DmiStatus;
using WchLink::DmiOperation;
namespace R = WchLink::Rvswd;

namespace
{
constexpr uint8_t CtrlGo = 0x80;
constexpr uint8_t CtrlRead = 0x01;
// A wire frame completes in well under 1 ms; this leaves ample target margin
// while keeping a failed engine far below the host's 5 s command timeout.
constexpr uint32_t EngineTimeoutUs = 5000;
// A target may reject a DMI access transiently with status 3. Host backends such
// as minichlink treat that status as final, so absorb it here as a real LinkE
// does. DMI acceptance is independent of abstract-command completion (which the
// host polls separately); 5 ms is therefore a deliberately generous bound.
constexpr uint32_t DmiBusyTimeoutUs = 5000;

// Inter-frame guard, in microseconds: minimum spacing between the end of one RVSWD
// frame and the START of the next, on the wire. Measured from the previous frame so
// the wait overlaps the USB turnaround instead of sitting on the reply
// critical path - we keep the full 8 us wire margin at ~zero latency cost.
// Overridable at build time (-D RVSWD_GUARD_US=n).
#ifndef RVSWD_GUARD_US
#define RVSWD_GUARD_US 8
#endif

// Map the raw 2-bit target status onto the transport-level DmiStatus.
DmiStatus mapStatus(uint8_t raw)
{
    switch (raw)
    {
    case R::kStatusOk:
    case R::kStatusOkAlt:
        return DmiStatus::Ok;
    case R::kStatusBusy:
        return DmiStatus::Busy;
    default:
        return DmiStatus::ProtocolFault; // kStatusFail (2)
    }
}
}

void Ch32PiocRvswd::init()
{
    clearDiagnostics();
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO;
    RCC->AHBPCENR |= RCC_AHBPeriph_IO2W;
    AFIO->PCFR1 = (AFIO->PCFR1 & ~AFIO_PCFR1_SWJ_CFG) | AFIO_PCFR1_SWJ_CFG_DISABLE;

    R8_SYS_CFG = 0;
    engineLoaded_ = false;
    // Park both wires as floating inputs until a transaction is requested.
    Ch32Gpio::floatPins(GPIOC, GPIO_Pin_18 | GPIO_Pin_19);
}

bool Ch32PiocRvswd::getDiagnostics(WchLink::DmiDiagnostics& diagnostics) const
{
    diagnostics = diagnostics_;
    return true;
}

void Ch32PiocRvswd::clearDiagnostics()
{
    diagnostics_ = {};
    diagnostics_.transport = WchLink::DmiTransport::Rvswd;
}

void Ch32PiocRvswd::latchError(DmiOperation operation, uint8_t address,
                               uint32_t data, DmiStatus status,
                               uint8_t rawStatus, const uint8_t* raw,
                               uint8_t rawLength, uint8_t receivedParity,
                               uint8_t expectedParity)
{
    if (diagnostics_.valid) return;

    diagnostics_.valid = true;
    diagnostics_.operation = operation;
    diagnostics_.address = address;
    diagnostics_.status = status;
    diagnostics_.rawStatus = rawStatus;
    diagnostics_.receivedParity = receivedParity;
    diagnostics_.expectedParity = expectedParity;
    diagnostics_.rawLength = rawLength > sizeof(diagnostics_.raw) ?
                             sizeof(diagnostics_.raw) : rawLength;
    if (raw != nullptr)
        memcpy(diagnostics_.raw, raw, diagnostics_.rawLength);
    diagnostics_.data = data;
}

void Ch32PiocRvswd::loadEngine()
{
    static const __attribute__((aligned(16))) unsigned char program[] =
        #include "../../pioc/tapioca_rvswd_inc.h"

    static_assert(sizeof(program) <= 4096, "PIOC program exceeds reserved SRAM");

    R8_SYS_CFG = 0;
    Ch32Gpio::configure(GPIOC, GPIO_Pin_18 | GPIO_Pin_19,
                        GPIO_CFGLR_OUT_10Mhz_AF_PP);
    memcpy(reinterpret_cast<void*>(PIOC_SRAM_BASE), program, sizeof(program));

    R8_DATA_REG0 = 0; // CTRL
    R8_DATA_REG1 = 0; // STATUS
    R32_DATA_REG4_7 = 0;
    R32_DATA_REG8_11 = 0;
    R32_DATA_REG12_15 = 0;

    R8_SYS_CFG = RB_MST_RESET;
    R8_SYS_CFG = RB_MST_IO_EN0 | RB_MST_IO_EN1;
    R8_SYS_CFG |= RB_MST_CLK_GATE;
    Delay_Ms(1); // let the eMCU reach WAIT_GO
    engineLoaded_ = true;
}

bool Ch32PiocRvswd::runFrame(uint8_t command)
{
    // Honour the spacing from the previous frame while allowing USB turnaround to
    // consume it. Elapsed-time arithmetic also treats long-idle timestamps safely.
#if RVSWD_GUARD_US > 0
    while ((uint32_t)(Time::micros() - lastFrameEndUs_) < RVSWD_GUARD_US)
    {
        /* spin remainder */
    }
#endif

    R8_DATA_REG1 = 0; // STATUS = busy
    __asm volatile("" ::: "memory");
    R8_DATA_REG0 = static_cast<uint8_t>(command | CtrlGo);

    // Sample Time::micros() lazily every 32 spin iterations so nominal frames
    // avoid TIM2 atomic rollover reads on every poll.
    uint32_t startedUs = 0;
    bool timerStarted = false;
    uint32_t poll = 0;
    while ((R8_DATA_REG0 & CtrlGo) != 0)
    {
        if ((++poll & 31u) == 0)
        {
            const uint32_t now = Time::micros();
            if (!timerStarted) { startedUs = now; timerStarted = true; }
            else if ((uint32_t)(now - startedUs) >= EngineTimeoutUs) break;
        }
    }
    while ((R8_DATA_REG0 & CtrlGo) == 0 && R8_DATA_REG1 == 0)
    {
        if ((++poll & 31u) == 0)
        {
            const uint32_t now = Time::micros();
            if (!timerStarted) { startedUs = now; timerStarted = true; }
            else if ((uint32_t)(now - startedUs) >= EngineTimeoutUs) break;
        }
    }
    if ((R8_DATA_REG0 & CtrlGo) == 0 && R8_DATA_REG1 != 0)
    {
        // Record the frame end; reply on USB without blocking.
#if RVSWD_GUARD_US > 0
        lastFrameEndUs_ = Time::micros();
#endif
        return true;
    }

    R8_SYS_CFG = 0;
    engineLoaded_ = false;
    return false;
}

bool Ch32PiocRvswd::connect()
{
    clearDiagnostics();
    if (!engineLoaded_) loadEngine();

    // WCH QingKe debug init (same DMI-level sequence as RVSWIO/minichlink): unlock
    // slave output, make the debug module active, then read DMCFGR back to exercise
    // the two-wire read+write path end to end. Its value is not portable: V203
    // accepts the setup but reads zero. The auto-port validates DMSTATUS instead.
    constexpr uint8_t DMCONTROL = 0x10;
    constexpr uint8_t DMCFGR = 0x7d;
    constexpr uint8_t DMSHDWCFGR = 0x7e;
    constexpr uint32_t kCfgUnlock = 0x5aa50000u | (1u << 10);

    // Protocol-level failures may recover on the repeated init writes. An engine
    // timeout cannot, so do not multiply it across the rest of the sequence.
    if (writeDmi(DMSHDWCFGR, kCfgUnlock) == DmiStatus::Timeout) return false;
    if (writeDmi(DMCFGR, kCfgUnlock) == DmiStatus::Timeout) return false;
    if (writeDmi(DMSHDWCFGR, kCfgUnlock) == DmiStatus::Timeout) return false;
    if (writeDmi(DMCFGR, kCfgUnlock) == DmiStatus::Timeout) return false;
    if (writeDmi(DMCONTROL, 0x80000001) == DmiStatus::Timeout) return false;
    if (writeDmi(DMCONTROL, 0x80000001) == DmiStatus::Timeout) return false;

    uint32_t cfg = 0;
    if (readDmi(DMCFGR, cfg) != DmiStatus::Ok) return false;
    return true;
}

WchLink::DmiStatus Ch32PiocRvswd::writeDmi(uint8_t address, uint32_t value)
{
    if (!engineLoaded_) loadEngine();

    R::HostFrame f = R::packWrite(address, value);
    R8_DATA_REG4 = f.bytes[0];
    R8_DATA_REG5 = f.bytes[1];
    R8_DATA_REG6 = f.bytes[2];
    R8_DATA_REG7 = f.bytes[3];
    R8_DATA_REG8 = f.bytes[4];
    R8_DATA_REG9 = f.bytes[5];

    uint32_t startedUs = 0;
    bool busyTimerStarted = false;
    while (true)
    {
        ++diagnostics_.wireFrames;
        if (!runFrame(0x00))
        {
            ++diagnostics_.timeouts;
            latchError(DmiOperation::Write, address, value, DmiStatus::Timeout,
                       0xff, nullptr, 0);
            return DmiStatus::Timeout;
        }

        uint8_t targ[R::kFrameBytes] = {};
        targ[0] = R8_DATA_REG11;
        const uint8_t rawStatus = R::unpackWriteStatus(targ);
        const DmiStatus status = mapStatus(rawStatus);
        if (status == DmiStatus::Ok) return status;
        if (status != DmiStatus::Busy)
        {
            ++diagnostics_.targetFaults;
            latchError(DmiOperation::Write, address, value, status,
                       rawStatus, targ, 1);
            return status;
        }
        ++diagnostics_.busyReplies;
        const uint32_t now = Time::micros();
        if (!busyTimerStarted) { startedUs = now; busyTimerStarted = true; }
        else if ((uint32_t)(now - startedUs) >= DmiBusyTimeoutUs)
        {
            latchError(DmiOperation::Write, address, value, DmiStatus::Busy,
                       rawStatus, targ, 1);
            return DmiStatus::Busy;
        }
    }
}

WchLink::DmiStatus Ch32PiocRvswd::readDmi(uint8_t address, uint32_t& value)
{
    if (!engineLoaded_) loadEngine();

    R::HostFrame f = R::packRead(address);
    R8_DATA_REG4 = f.bytes[0];
    R8_DATA_REG5 = f.bytes[1];

    uint32_t startedUs = 0;
    bool busyTimerStarted = false;
    while (true)
    {
        ++diagnostics_.wireFrames;
        if (!runFrame(CtrlRead))
        {
            ++diagnostics_.timeouts;
            latchError(DmiOperation::Read, address, 0, DmiStatus::Timeout,
                       0xff, nullptr, 0);
            return DmiStatus::Timeout;
        }

        uint8_t targ[R::kFrameBytes] = {};
        targ[0] = R8_DATA_REG11;
        targ[1] = R8_DATA_REG12;
        targ[2] = R8_DATA_REG13;
        targ[3] = R8_DATA_REG14;
        targ[4] = R8_DATA_REG15;

        const R::ReadReply rep = R::unpackRead(targ);
        const DmiStatus status = mapStatus(rep.status);
        const uint8_t receivedParity = static_cast<uint8_t>(targ[4] >> 7);
        const uint8_t expectedParity = R::xorBits(rep.data);
        // Data and parity are undefined while the target reports busy.
        if (status == DmiStatus::Busy)
        {
            ++diagnostics_.busyReplies;
            const uint32_t now = Time::micros();
            if (!busyTimerStarted) { startedUs = now; busyTimerStarted = true; }
            else if ((uint32_t)(now - startedUs) >= DmiBusyTimeoutUs)
            {
                latchError(DmiOperation::Read, address, rep.data, DmiStatus::Busy,
                           rep.status, targ, 5, receivedParity, expectedParity);
                return DmiStatus::Busy;
            }
            continue;
        }
        if (status != DmiStatus::Ok)
        {
            ++diagnostics_.targetFaults;
            latchError(DmiOperation::Read, address, rep.data, status,
                       rep.status, targ, 5, receivedParity, expectedParity);
            return status;
        }
        if (!rep.parityOk)
        {
            ++diagnostics_.parityErrors;
            latchError(DmiOperation::Read, address, rep.data, DmiStatus::Parity,
                       rep.status, targ, 5, receivedParity, expectedParity);
            return DmiStatus::Parity;
        }
        value = rep.data;
        return DmiStatus::Ok;
    }
}

void Ch32PiocRvswd::disconnect()
{
    R8_SYS_CFG = 0;
    engineLoaded_ = false;
    Ch32Gpio::floatPins(GPIOC, GPIO_Pin_18 | GPIO_Pin_19);
}
