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
constexpr uint8_t kDmStatus = 0x11;
constexpr uint8_t kDmHartInfo = 0x12;
constexpr uint8_t kDmAbstractCs = 0x16;
constexpr uint8_t kDmCommand = 0x17;
constexpr uint8_t kDmAbstractAuto = 0x18;
constexpr uint8_t kDmProgBuf0 = 0x20;
constexpr uint8_t kDmProgBuf1 = 0x21;
constexpr uint8_t kDmProgBuf2 = 0x22;

constexpr uint32_t kDmStatusAllHalted = 1u << 9;
constexpr uint32_t kDmStatusAllRunning = 1u << 11;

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

bool waitDmStatus(IDmi& port, uint32_t mask, uint32_t expected,
                  uint32_t pollLimit = 256)
{
    for (uint32_t i = 0; i < pollLimit; ++i)
    {
        uint32_t status = 0;
        if (!readDmiRetry(port, kDmStatus, status)) return false;
        if ((status & mask) == expected) return true;
    }
    return false;
}

bool disableAutoExecSafely(IDmi& port)
{
    const bool idle = waitAbstract(port);
    const bool disabled = writeDmiRetry(port, kDmAbstractAuto, 0);
    return idle && disabled;
}

bool saveSeqRegs(IDmi& port, SavedSeqRegs& saved)
{
    saved.valid = false;
    if (!readRegister(port, kRegX8, saved.x8) ||
        !readRegister(port, kRegX9, saved.x9) ||
        !readRegister(port, kRegX10, saved.x10) ||
        !readRegister(port, kRegX11, saved.x11))
        return false;
    saved.valid = true;
    return true;
}

bool restoreSeqRegs(IDmi& port, SavedSeqRegs& saved)
{
    if (!saved.valid) return true;
    saved.valid = false;
    clearAbstractError(port);
    const bool r8 = writeRegister(port, kRegX8, saved.x8);
    const bool r9 = writeRegister(port, kRegX9, saved.x9);
    const bool r10 = writeRegister(port, kRegX10, saved.x10);
    const bool r11 = writeRegister(port, kRegX11, saved.x11);
    return r8 && r9 && r10 && r11;
}

bool prepareSequentialDataPointers(IDmi& port, SavedSeqRegs* saved)
{
    uint32_t hartInfo = 0;
    if (!writeDmiRetry(port, kDmAbstractAuto, 0) ||
        !clearAbstractError(port) ||
        !readDmiRetry(port, kDmHartInfo, hartInfo))
        return false;

    if (saved != nullptr && !saveSeqRegs(port, *saved))
        return false;

    const uint32_t data0Address = 0xe0000000u | (hartInfo & 0x7ffu);
    if (!writeRegister(port, kRegX10, data0Address) ||
        !writeRegister(port, kRegX11, data0Address + 4u))
    {
        if (saved != nullptr) restoreSeqRegs(port, *saved);
        return false;
    }
    return true;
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

    uint32_t savedX8 = 0;
    if (!readRegister(port, kRegX8, savedX8)) return false;

    // c.lw x8, 0(x8); c.ebreak
    const bool ok =
        writeDmiRetry(port, kDmProgBuf0, 0x90024000u) &&
        writeDmiRetry(port, kDmData0, address) &&
        writeDmiRetry(port, kDmCommand, accessRegister(kRegX8, true, true, true)) &&
        waitAbstract(port) &&
        readRegister(port, kRegX8, value);

    clearAbstractError(port);
    const bool restored = writeRegister(port, kRegX8, savedX8);
    return ok && restored;
}

bool writeWord(IDmi& port, uint32_t address, uint32_t value)
{
    if ((address & 3u) != 0) return false;
    if (!writeDmiRetry(port, kDmAbstractAuto, 0) ||
        !clearAbstractError(port))
        return false;

    uint32_t savedX8 = 0;
    uint32_t savedX9 = 0;
    if (!readRegister(port, kRegX8, savedX8) ||
        !readRegister(port, kRegX9, savedX9))
        return false;

    // c.sw x8, 0(x9); c.ebreak
    const bool ok =
        writeDmiRetry(port, kDmProgBuf0, 0x9002c080u) &&
        writeRegister(port, kRegX9, address) &&
        writeRegister(port, kRegX8, value) &&
        writeDmiRetry(port, kDmCommand, accessRegister(0, false, false, true)) &&
        waitAbstract(port);

    clearAbstractError(port);
    const bool restoredX8 = writeRegister(port, kRegX8, savedX8);
    const bool restoredX9 = writeRegister(port, kRegX9, savedX9);
    return ok && restoredX8 && restoredX9;
}

bool beginSequentialWrite(IDmi& port, uint32_t address, uint32_t firstValue,
                          SavedSeqRegs* saved)
{
    if ((address & 3u) != 0 || !prepareSequentialDataPointers(port, saved))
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
        disableAutoExecSafely(port);
        if (saved != nullptr) restoreSeqRegs(port, *saved);
        return false;
    }
    return true;
}

bool writeSequentialWord(IDmi& port, uint32_t value)
{
    if (!waitAbstract(port) || !writeDmiRetry(port, kDmData0, value))
    {
        disableAutoExecSafely(port);
        return false;
    }
    return true;
}

bool beginSequentialRead(IDmi& port, uint32_t address, SavedSeqRegs* saved)
{
    if ((address & 3u) != 0 || !prepareSequentialDataPointers(port, saved))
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
        disableAutoExecSafely(port);
        if (saved != nullptr) restoreSeqRegs(port, *saved);
        return false;
    }
    return true;
}

bool readSequentialWord(IDmi& port, uint32_t& value, bool last)
{
    if (!waitAbstract(port))
    {
        writeDmiRetry(port, kDmAbstractAuto, 0);
        return false;
    }
    if (last && !writeDmiRetry(port, kDmAbstractAuto, 0))
        return false;
    if (!readDmiRetry(port, kDmData0, value))
    {
        disableAutoExecSafely(port);
        return false;
    }
    return true;
}

bool endSequentialAccess(IDmi& port, SavedSeqRegs* saved)
{
    const bool stopped = disableAutoExecSafely(port);
    const bool restored = saved != nullptr ? restoreSeqRegs(port, *saved) : true;
    return stopped && restored;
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
    disableAutoExecSafely(port);
    if (!writeDmiRetry(port, kDmControl, 0x80000003u) || // haltreq | ndmreset | dmactive
        !writeDmiRetry(port, kDmControl, 0x90000001u) || // haltreq | ackhavereset | dmactive
        !waitDmStatus(port, kDmStatusAllHalted, kDmStatusAllHalted) ||
        !writeDmiRetry(port, kDmControl, 0x40000001u) || // resumereq | dmactive
        !waitDmStatus(port, kDmStatusAllRunning, kDmStatusAllRunning))
        return false;
    return writeDmiRetry(port, kDmControl, 0x00000001u); // dmactive
}

bool resetAndHalt(IDmi& port)
{
    disableAutoExecSafely(port);
    const bool halted =
        writeDmiRetry(port, kDmControl, 0x80000003u) &&
        writeDmiRetry(port, kDmControl, 0x90000001u) &&
        waitDmStatus(port, kDmStatusAllHalted, kDmStatusAllHalted);
    const bool cleared = writeDmiRetry(port, kDmControl, 0x00000001u);
    clearAbstractError(port);
    return halted && cleared;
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
    constexpr uint32_t kStatrWrprtErr = 1u << 4;
    constexpr uint32_t kStatrEop = 1u << 5;
    constexpr uint32_t kCtlrMer = 1u << 2;
    constexpr uint32_t kCtlrStrt = 1u << 6;
    constexpr uint32_t kCtlrLock = 1u << 7;

    if (!writeWord(port, kFlashKeyr, kKey1) ||
        !writeWord(port, kFlashKeyr, kKey2))
        return false;

    // Clear sticky error/EOP flags before starting mass erase.
    if (!writeWord(port, kFlashStatr, kStatrWrprtErr | kStatrEop))
        return false;

    uint32_t ctlr = 0;
    if (!readWord(port, kFlashCtlr, ctlr) ||
        !writeWord(port, kFlashCtlr, ctlr | kCtlrMer) ||
        !writeWord(port, kFlashCtlr, ctlr | kCtlrMer | kCtlrStrt))
        return false;

    bool ok = false;
    for (uint32_t i = 0; i < 50000; ++i)
    {
        uint32_t statr = 0;
        if (!readWord(port, kFlashStatr, statr)) break;
        if ((statr & kStatrBsy) == 0)
        {
            ok = (statr & kStatrWrprtErr) == 0;
            writeWord(port, kFlashStatr, kStatrWrprtErr | kStatrEop);
            break;
        }
    }

    if (readWord(port, kFlashCtlr, ctlr))
        writeWord(port, kFlashCtlr, (ctlr & ~kCtlrMer) | kCtlrLock);
    return ok;
}

} // namespace RiscvDebug
} // namespace WchLink
