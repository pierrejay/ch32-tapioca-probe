#include "riscv_debug.hpp"

namespace WchLink
{
namespace RiscvDebug
{
namespace
{

constexpr uint8_t kDmData0 = 0x04;
constexpr uint8_t kDmData1 = 0x05;
constexpr uint8_t kDmControl = 0x10;
constexpr uint8_t kDmHartInfo = 0x12;
constexpr uint8_t kDmAbstractCs = 0x16;
constexpr uint8_t kDmCommand = 0x17;
constexpr uint8_t kDmAbstractAuto = 0x18;
constexpr uint8_t kDmProgBuf0 = 0x20;
constexpr uint8_t kDmProgBuf1 = 0x21;
constexpr uint8_t kDmProgBuf2 = 0x22;

constexpr uint32_t kAbstractSize32 = 2u << 20;
constexpr uint32_t kAbstractPostExec = 1u << 18;
constexpr uint32_t kAbstractTransfer = 1u << 17;
constexpr uint32_t kAbstractWrite = 1u << 16;

constexpr uint32_t kAbstractBusy = 1u << 12;
constexpr uint32_t kAbstractCmdErrMask = 7u << 8;

constexpr unsigned kDmiBusyRetries = 16;

constexpr uint32_t accessRegister(uint16_t reg, bool write,
                                  bool transfer, bool postExec)
{
    return kAbstractSize32 |
           (write ? kAbstractWrite : 0u) |
           (transfer ? kAbstractTransfer : 0u) |
           (postExec ? kAbstractPostExec : 0u) |
           reg;
}

bool readDmiRetry(IDmi& port, uint8_t address, uint32_t& value)
{
    for (unsigned attempt = 0; attempt < kDmiBusyRetries; ++attempt)
    {
        const DmiStatus st = port.readDmi(address, value);
        if (st == DmiStatus::Ok) return true;
        if (st != DmiStatus::Busy) return false;
    }
    return false;
}

bool writeDmiRetry(IDmi& port, uint8_t address, uint32_t value)
{
    for (unsigned attempt = 0; attempt < kDmiBusyRetries; ++attempt)
    {
        const DmiStatus st = port.writeDmi(address, value);
        if (st == DmiStatus::Ok) return true;
        if (st != DmiStatus::Busy) return false;
    }
    return false;
}

bool prepareSequentialDataPointers(IDmi& port)
{
    uint32_t hartInfo = 0;
    if (!writeDmiRetry(port, kDmAbstractAuto, 0) ||
        !clearAbstractError(port) ||
        !readDmiRetry(port, kDmHartInfo, hartInfo))
        return false;

    const uint32_t data0Address = 0xe0000000u | (hartInfo & 0x7ffu);
    return writeRegister(port, kRegX10, data0Address) &&
           writeRegister(port, kRegX11, data0Address + 4u);
}

} // namespace

bool clearAbstractError(IDmi& port)
{
    return writeDmiRetry(port, kDmAbstractCs, kAbstractCmdErrMask);
}

bool waitAbstract(IDmi& port, uint32_t pollLimit)
{
    for (uint32_t i = 0; i < pollLimit; ++i)
    {
        uint32_t cs = 0;
        if (!readDmiRetry(port, kDmAbstractCs, cs)) return false;
        if ((cs & kAbstractBusy) != 0) continue;
        if ((cs & kAbstractCmdErrMask) == 0) return true;
        clearAbstractError(port);
        return false;
    }
    return false;
}

bool readRegister(IDmi& port, uint16_t reg, uint32_t& value)
{
    if (!writeDmiRetry(port, kDmAbstractAuto, 0) ||
        !writeDmiRetry(port, kDmCommand, accessRegister(reg, false, true, false)) ||
        !waitAbstract(port))
        return false;
    return readDmiRetry(port, kDmData0, value);
}

bool writeRegister(IDmi& port, uint16_t reg, uint32_t value)
{
    if (!writeDmiRetry(port, kDmAbstractAuto, 0) ||
        !writeDmiRetry(port, kDmData0, value) ||
        !writeDmiRetry(port, kDmCommand, accessRegister(reg, true, true, false)))
        return false;
    return waitAbstract(port);
}

bool readWord(IDmi& port, uint32_t address, uint32_t& value)
{
    if ((address & 3u) != 0) return false;
    if (!writeDmiRetry(port, kDmAbstractAuto, 0) ||
        !clearAbstractError(port))
        return false;
    // c.lw x8, 0(x8); c.ebreak
    if (!writeDmiRetry(port, kDmProgBuf0, 0x90024000u) ||
        !writeDmiRetry(port, kDmData0, address) ||
        !writeDmiRetry(port, kDmCommand, accessRegister(kRegX8, true, true, true)) ||
        !waitAbstract(port))
        return false;
    return readRegister(port, kRegX8, value);
}

bool writeWord(IDmi& port, uint32_t address, uint32_t value)
{
    if ((address & 3u) != 0) return false;
    if (!writeDmiRetry(port, kDmAbstractAuto, 0) ||
        !clearAbstractError(port))
        return false;
    // c.sw x8, 0(x9); c.ebreak
    if (!writeDmiRetry(port, kDmProgBuf0, 0x9002c080u) ||
        !writeRegister(port, kRegX9, address) ||
        !writeRegister(port, kRegX8, value) ||
        !writeDmiRetry(port, kDmCommand, accessRegister(0, false, false, true)))
        return false;
    return waitAbstract(port);
}

bool beginSequentialWrite(IDmi& port, uint32_t address, uint32_t firstValue)
{
    if ((address & 3u) != 0 || !prepareSequentialDataPointers(port))
        return false;

    // c.lw x8,0(x10); c.lw x9,0(x11)
    // c.sw x8,0(x9);  c.addi x9,4
    // c.sw x9,0(x11); c.ebreak
    if (!writeDmiRetry(port, kDmProgBuf0, 0x41844100u) ||
        !writeDmiRetry(port, kDmProgBuf1, 0x0491c080u) ||
        !writeDmiRetry(port, kDmProgBuf2, 0x9002c184u) ||
        !writeDmiRetry(port, kDmData1, address) ||
        !writeDmiRetry(port, kDmData0, firstValue) ||
        !writeDmiRetry(port, kDmCommand, accessRegister(0, false, false, true)) ||
        !waitAbstract(port) ||
        !writeDmiRetry(port, kDmAbstractAuto, 1u))
    {
        writeDmiRetry(port, kDmAbstractAuto, 0);
        return false;
    }
    return true;
}

bool writeSequentialWord(IDmi& port, uint32_t value)
{
    if (writeDmiRetry(port, kDmData0, value)) return true;
    writeDmiRetry(port, kDmAbstractAuto, 0);
    return false;
}

bool beginSequentialRead(IDmi& port, uint32_t address)
{
    if ((address & 3u) != 0 || !prepareSequentialDataPointers(port))
        return false;

    // c.lw x8,0(x11); c.lw x9,0(x8)
    // c.addi x8,4;    c.sw x9,0(x10)
    // c.sw x8,0(x11); c.ebreak
    if (!writeDmiRetry(port, kDmProgBuf0, 0x40044180u) ||
        !writeDmiRetry(port, kDmProgBuf1, 0xc1040411u) ||
        !writeDmiRetry(port, kDmProgBuf2, 0x9002c180u) ||
        !writeDmiRetry(port, kDmData1, address) ||
        !writeDmiRetry(port, kDmCommand, accessRegister(0, false, false, true)) ||
        !waitAbstract(port) ||
        !writeDmiRetry(port, kDmAbstractAuto, 1u))
    {
        writeDmiRetry(port, kDmAbstractAuto, 0);
        return false;
    }
    return true;
}

bool readSequentialWord(IDmi& port, uint32_t& value, bool last)
{
    if (last)
    {
        if (!writeDmiRetry(port, kDmAbstractAuto, 0) || !waitAbstract(port))
        {
            writeDmiRetry(port, kDmAbstractAuto, 0);
            return false;
        }
    }
    if (!readDmiRetry(port, kDmData0, value))
    {
        writeDmiRetry(port, kDmAbstractAuto, 0);
        return false;
    }
    return true;
}

bool endSequentialAccess(IDmi& port)
{
    const bool disabled = writeDmiRetry(port, kDmAbstractAuto, 0);
    return disabled && waitAbstract(port);
}

bool executeRamFunction(IDmi& port,
                        uint32_t entryAddress,
                        uint32_t stackPointer,
                        uint32_t a0,
                        uint32_t a1,
                        uint32_t a2,
                        uint32_t& resultA0,
                        uint32_t pollLimit)
{
    if (!writeDmiRetry(port, kDmAbstractAuto, 0) ||
        !clearAbstractError(port))
        return false;

    if (stackPointer != 0 && !writeRegister(port, kRegX2, stackPointer))
        return false;
    if (!writeRegister(port, kRegX10, a0) ||
        !writeRegister(port, kRegX11, a1) ||
        !writeRegister(port, kRegX12, a2))
        return false;

    // jalr x0, 0(x8): jumps from Program Buffer into target RAM; the routine's
    // final ebreak returns to the Debug Module and clears ABSTRACTCS.busy.
    constexpr uint32_t kInsnJalrX8 = 0x00040067u;
    if (!writeDmiRetry(port, kDmProgBuf0, kInsnJalrX8) ||
        !writeDmiRetry(port, kDmData0, entryAddress) ||
        !writeDmiRetry(port, kDmCommand, accessRegister(kRegX8, true, true, true)))
        return false;

    if (!waitAbstract(port, pollLimit))
    {
        // Recover by resetting and halting the hart if the RAM routine wedged.
        resetAndHalt(port);
        return false;
    }

    return readRegister(port, kRegX10, resultA0);
}

bool resetAndRun(IDmi& port)
{
    writeDmiRetry(port, kDmAbstractAuto, 0);
    return writeDmiRetry(port, kDmControl, 0x80000003u) && // haltreq | ndmreset | dmactive
           writeDmiRetry(port, kDmControl, 0x90000001u) && // haltreq | ackhavereset | dmactive
           writeDmiRetry(port, kDmControl, 0x40000001u) && // resumereq | dmactive
           writeDmiRetry(port, kDmControl, 0x00000001u);   // dmactive
}

bool resetAndHalt(IDmi& port)
{
    writeDmiRetry(port, kDmAbstractAuto, 0);
    const bool ok =
        writeDmiRetry(port, kDmControl, 0x80000003u) &&
        writeDmiRetry(port, kDmControl, 0x90000001u);
    clearAbstractError(port);
    return ok;
}

bool massEraseFpec(IDmi& port)
{
    constexpr uint32_t kFlashBase = 0x40022000u;
    constexpr uint32_t kFlashKeyr = kFlashBase + 0x04u;
    constexpr uint32_t kFlashStatr = kFlashBase + 0x0cu;
    constexpr uint32_t kFlashCtlr = kFlashBase + 0x10u;
    constexpr uint32_t kKey1 = 0x45670123u;
    constexpr uint32_t kKey2 = 0xcdef89abu;
    constexpr uint32_t kStatrBsy = 1u << 0;
    constexpr uint32_t kCtlrMer = 1u << 2;
    constexpr uint32_t kCtlrStrt = 1u << 6;

    if (!writeWord(port, kFlashKeyr, kKey1) ||
        !writeWord(port, kFlashKeyr, kKey2))
        return false;

    uint32_t ctlr = 0;
    if (!readWord(port, kFlashCtlr, ctlr) ||
        !writeWord(port, kFlashCtlr, ctlr | kCtlrMer) ||
        !writeWord(port, kFlashCtlr, ctlr | kCtlrMer | kCtlrStrt))
        return false;

    bool done = false;
    for (uint32_t i = 0; i < 50000; ++i)
    {
        uint32_t statr = 0;
        if (!readWord(port, kFlashStatr, statr)) return false;
        if ((statr & kStatrBsy) == 0)
        {
            done = true;
            break;
        }
    }
    if (!done) return false;

    if (!readWord(port, kFlashCtlr, ctlr)) return false;
    return writeWord(port, kFlashCtlr, ctlr & ~kCtlrMer);
}

} // namespace RiscvDebug
} // namespace WchLink
