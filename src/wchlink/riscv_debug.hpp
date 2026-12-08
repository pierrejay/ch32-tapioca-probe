#pragma once

#include <stdint.h>

#include "dmi_interface.hpp"

namespace WchLink
{

// Hardware-independent RISC-V Debug Module helpers built strictly over IDmi.
// Provides register access, single-word and autoexec sequential target-memory
// access, target-RAM function execution (ebreak-terminated), reset, and FPEC
// mass erase.
namespace RiscvDebug
{

constexpr uint16_t kRegX2 = 0x1002;  // sp
constexpr uint16_t kRegX8 = 0x1008;  // s0
constexpr uint16_t kRegX9 = 0x1009;  // s1
constexpr uint16_t kRegX10 = 0x100a; // a0
constexpr uint16_t kRegX11 = 0x100b; // a1
constexpr uint16_t kRegX12 = 0x100c; // a2

bool clearAbstractError(IDmi& port);
bool waitAbstract(IDmi& port, uint32_t pollLimit = 2000);

bool readRegister(IDmi& port, uint16_t reg, uint32_t& value);
bool writeRegister(IDmi& port, uint16_t reg, uint32_t value);

bool readWord(IDmi& port, uint32_t address, uint32_t& value);
bool writeWord(IDmi& port, uint32_t address, uint32_t value);

struct SavedSeqRegs
{
    uint32_t x8;
    uint32_t x9;
    uint32_t x10;
    uint32_t x11;
    bool valid;
};

// Contiguous 32-bit target memory streaming via WCH Debug Module DATA0 autoexec
// and a Program Buffer sequence that auto-increments the address in DATA1.
// Pass a non-null `saved` to preserve x8..x11 across passive inspection reads.
bool beginSequentialWrite(IDmi& port, uint32_t address, uint32_t firstValue,
                          SavedSeqRegs* saved = nullptr);
bool writeSequentialWord(IDmi& port, uint32_t value);

bool beginSequentialRead(IDmi& port, uint32_t address,
                         SavedSeqRegs* saved = nullptr);
bool readSequentialWord(IDmi& port, uint32_t& value, bool last);

bool endSequentialAccess(IDmi& port, SavedSeqRegs* saved = nullptr);

// Invokes a target-RAM function at entryAddress with standard RISC-V arguments
// (sp, a0, a1, a2). The target routine must terminate with ebreak and return
// its status in a0.
bool executeRamFunction(IDmi& port,
                        uint32_t entryAddress,
                        uint32_t stackPointer,
                        uint32_t a0,
                        uint32_t a1,
                        uint32_t a2,
                        uint32_t& resultA0,
                        uint32_t pollLimit = 200000);

// Resets the target hart and resumes execution from the reset vector.
bool resetAndRun(IDmi& port);

// Resets the target hart and leaves it halted in debug mode.
bool resetAndHalt(IDmi& port);

// Mass-erases standard WCH FPEC code flash (0x40022000: CH32V103/V20x/V30x/
// X035/V003/L103/V317).
bool massEraseFpec(IDmi& port);

} // namespace RiscvDebug

} // namespace WchLink
