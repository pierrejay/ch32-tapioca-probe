#include "protocol.hpp"

#include "riscv_debug.hpp"

namespace WchLink
{
namespace
{

// Reply framing constants (see docs/wch-link-usb-protocol.md).
constexpr uint8_t kCmdPrefix = 0x81;   // host -> probe
constexpr uint8_t kReplyPrefix = 0x82; // probe -> host

// Command families (rx[1]).
constexpr uint8_t kFamilyWriteRegion = 0x01; // 81 01 08 <addr:be> <len:be>
constexpr uint8_t kFamilyProgram = 0x02;     // 81 02 01 <op>
constexpr uint8_t kFamilyReadRegion = 0x03;  // 81 03 08 <addr:be> <len:be>
constexpr uint8_t kFamilyConfig = 0x06;      // 81 06 ... (flash protect checks)
constexpr uint8_t kFamilyDmi = 0x08;         // 81 08 06 <reg> <d3..d0> <op>
constexpr uint8_t kFamilyReset = 0x0b;       // 81 0b 01 <mode>
constexpr uint8_t kFamilySpeed = 0x0c;       // 81 0c 02 <family> <speed>
constexpr uint8_t kFamilyControl = 0x0d;
constexpr uint8_t kFamilyChipInfo = 0x11;    // 81 11 01 <family> (ESIG + UID)
constexpr uint8_t kFamilyDiagnostics = 0x7f; // Tapioca-private, never sent by WCH hosts.

// Program subcommands (rx[3]) for the 0x02 family.
constexpr uint8_t kProgEraseFlash = 0x01;
constexpr uint8_t kProgWriteFlash = 0x02;
constexpr uint8_t kProgWriteFlashVerify = 0x04;
constexpr uint8_t kProgWriteFlashOp = 0x05;
constexpr uint8_t kProgPrepare = 0x06;
constexpr uint8_t kProgCommitFlashOp = 0x07;
constexpr uint8_t kProgEnd = 0x08;
constexpr uint8_t kProgCommitFlashOpV103 = 0x0b;
constexpr uint8_t kProgReadMemory = 0x0c;

// ConfigChip subcommands (rx[3]) for the 0x06 family.
constexpr uint8_t kCfgCheckReadProtect = 0x01;
constexpr uint8_t kCfgCheckWriteProtect = 0x04;
constexpr uint8_t kFlagReadProtected = 0x01;
constexpr uint8_t kFlagReadUnprotected = 0x02;
constexpr uint8_t kFlagWriteUnprotected = 0x00;
constexpr uint8_t kFlagWriteProtected = 0x01;

// Reset subcommands (rx[3]) for the 0x0b family.
constexpr uint8_t kResetSoft = 0x01;
constexpr uint8_t kResetChip = 0x02;
constexpr uint8_t kResetNormal = 0x03;

// Control subcommands (rx[3]) for the 0x0d family.
constexpr uint8_t kCtrlIdentify = 0x01;
constexpr uint8_t kCtrlConnect = 0x02;
constexpr uint8_t kCtrlHold = 0x03;
constexpr uint8_t kCtrlGetRomRamSplit = 0x04;
constexpr uint8_t kCtrlPower3v3On = 0x09;
constexpr uint8_t kCtrlPower3v3Off = 0x0a;
constexpr uint8_t kCtrlResetLow = 0x13;
constexpr uint8_t kCtrlStop = 0xff;

constexpr uint8_t kDiagQuery = 0x00;
constexpr uint8_t kDiagClear = 0x01;

// DMI operation codes (rx[8]).
constexpr uint8_t kDmiOpRead = 0x01;
constexpr uint8_t kDmiOpWrite = 0x02;
constexpr uint8_t kDmiChipId = 0x7f;

constexpr uint8_t kChipFamilyV10x = 0x01;
constexpr uint8_t kChipFamilyV20x = 0x05;
constexpr uint8_t kChipFamilyV30x = 0x06;
constexpr uint8_t kChipFamilyCh58x = 0x07;
constexpr uint8_t kChipFamilyV003 = 0x09;
constexpr uint8_t kChipFamilyCh59x = 0x0b;
constexpr uint8_t kChipFamilyCh643 = 0x0c;
constexpr uint8_t kChipFamilyX03x = 0x0d;
constexpr uint8_t kChipFamilyL103 = 0x0e;
constexpr uint8_t kChipFamilyCh641 = 0x49;
constexpr uint8_t kChipFamilyCh585 = 0x4b;
constexpr uint8_t kChipFamilyV00x = 0x4e;
constexpr uint8_t kChipFamilyV317 = 0x86;
constexpr uint8_t kChipFamilyH41x = 0xc6;
constexpr uint8_t kChipFamilyV205 = 0xce;

// Reply status bytes: 0x02/0x03 are errors to the host (pgm-wch-linke.c:310,330).
constexpr uint8_t kStatusOk = 0x00;
constexpr uint8_t kStatusBusy = 0x03;
constexpr uint8_t kStatusError = 0x02;

// Firmware version reported by identify. Host prints these but does not branch on
// them; the load-bearing field is the LinkE type byte.
constexpr uint8_t kFirmwareMajor = 0x02;
constexpr uint8_t kFirmwareMinor = 0x08;

constexpr uint8_t kDmiReplyLen = 9;
constexpr size_t kChipInfoReplyLen = 20;
constexpr size_t kDiagnosticsReplyLen = 43;

// Standard WCH FPEC / ESIG addresses (CH32V103/V20x/V30x/X035/V003/L103/V317).
constexpr uint32_t kFlashObrAddr = 0x4002201cu;
constexpr uint32_t kFlashWprAddr = 0x40022020u;
constexpr uint32_t kFlashObrRdprtBit = 1u << 1;
constexpr uint32_t kEsigFlacapAddr = 0x1ffff7e0u;
constexpr uint32_t kEsigUid1Addr = 0x1ffff7e8u;
constexpr uint32_t kEsigUid2Addr = 0x1ffff7ecu;
constexpr uint32_t kEsigUid3Addr = 0x1ffff7f0u;

// WCH flash_op bitmask flags passed in a0 (verified by disassembly of
// CH32V003, CH32V307, CH643 and CH583 blobs from ch32-rs/wlink).
constexpr uint32_t kFlashOpUnlock = 0x01u;
constexpr uint32_t kFlashOpMassErase = 0x02u;
constexpr uint32_t kFlashOpPageErase = 0x04u;
constexpr uint32_t kFlashOpProgram = 0x08u;
constexpr uint32_t kFlashOpVerify = 0x10u;

struct RamProfile
{
    uint32_t codeAddr;
    uint32_t dataAddr;
    uint32_t checksumAddr;
    uint32_t stackPointer;
    uint32_t writePackSize;
    uint32_t pageSize;
    bool hasFpec;
    bool checksumIncludesPagePadding;
};

bool findRamProfile(uint8_t family, RamProfile& out)
{
    switch (family)
    {
        case kChipFamilyV003:
        case kChipFamilyCh641:
            out = {0x20000000u, 0x20000200u, 0x20000610u, 0x200007fcu,
                   1024u, 64u, true, false};
            return true;

        case kChipFamilyV00x:
            // CH32V002/004/005/006/007: 1 KiB chunks, 256-byte flash pages.
            out = {0x20000000u, 0x20000200u, 0x20000610u, 0x200007fcu,
                   1024u, 256u, true, false};
            return true;

        case kChipFamilyCh58x:
        case kChipFamilyCh59x:
        case kChipFamilyCh585:
            // CH5xx BLE parts use their own flash controller (no FPEC at
            // 0x40022000) and sum the full 256-byte padded page on verify.
            out = {0x20004000u, 0x20005000u, 0x20006010u, 0x20006400u,
                   4096u, 256u, false, true};
            return true;

        case kChipFamilyH41x:
            out = {0x20100000u, 0x20101000u, 0x20102010u, 0x20102400u,
                   4096u, 256u, true, false};
            return true;

        case kChipFamilyV10x:
        case kChipFamilyV20x:
        case kChipFamilyV30x:
        case kChipFamilyCh643:
        case kChipFamilyX03x:
        case kChipFamilyL103:
        case kChipFamilyV317:
        case kChipFamilyV205:
            out = {0x20000000u, 0x20001000u, 0x20002010u, 0x20002400u,
                   4096u, 256u, true, false};
            return true;

        default:
            return false;
    }
}

uint8_t statusByte(DmiStatus status)
{
    switch (status)
    {
        case DmiStatus::Ok: return kStatusOk;
        case DmiStatus::Busy: return kStatusBusy;
        default: return kStatusError;
    }
}

Result replyByte(uint8_t* tx, uint8_t family, uint8_t value, Status status)
{
    tx[0] = kReplyPrefix;
    tx[1] = family;
    tx[2] = 0x01;
    tx[3] = value;
    return {4, status};
}

// Minimal non-empty acknowledgement for commands whose reply the host ignores.
// Preserves the "never stall EP1" invariant without inventing WCH payload bytes.
Result ack(uint8_t* tx, uint8_t family, Status status)
{
    return replyByte(tx, family, kStatusOk, status);
}

void writeDmiReply(uint8_t* tx, uint8_t reg, uint32_t data, uint8_t status)
{
    tx[0] = kReplyPrefix;
    tx[1] = kFamilyDmi;
    tx[2] = 0x06;
    tx[3] = reg;
    tx[4] = static_cast<uint8_t>(data >> 24);
    tx[5] = static_cast<uint8_t>(data >> 16);
    tx[6] = static_cast<uint8_t>(data >> 8);
    tx[7] = static_cast<uint8_t>(data);
    tx[8] = status;
}

uint32_t readU32Be(const uint8_t* in)
{
    return (static_cast<uint32_t>(in[0]) << 24) |
           (static_cast<uint32_t>(in[1]) << 16) |
           (static_cast<uint32_t>(in[2]) << 8) |
           static_cast<uint32_t>(in[3]);
}

uint32_t readU32Le(const uint8_t* in)
{
    return static_cast<uint32_t>(in[0]) |
           (static_cast<uint32_t>(in[1]) << 8) |
           (static_cast<uint32_t>(in[2]) << 16) |
           (static_cast<uint32_t>(in[3]) << 24);
}

void writeU32Be(uint8_t* out, uint32_t value)
{
    out[0] = static_cast<uint8_t>(value >> 24);
    out[1] = static_cast<uint8_t>(value >> 16);
    out[2] = static_cast<uint8_t>(value >> 8);
    out[3] = static_cast<uint8_t>(value);
}

Result buildDiagnostics(IDmi& port, uint8_t* tx)
{
    DmiDiagnostics diagnostics;
    const bool supported = port.getDiagnostics(diagnostics);

    tx[0] = kReplyPrefix;
    tx[1] = kFamilyDiagnostics;
    tx[2] = static_cast<uint8_t>(kDiagnosticsReplyLen - 3);
    tx[3] = 0x01; // diagnostics format version
    tx[4] = supported ? 1 : 0;
    tx[5] = diagnostics.valid ? 1 : 0;
    tx[6] = static_cast<uint8_t>(diagnostics.transport);
    tx[7] = static_cast<uint8_t>(diagnostics.operation);
    tx[8] = diagnostics.address;
    tx[9] = static_cast<uint8_t>(diagnostics.status);
    tx[10] = diagnostics.rawStatus;
    tx[11] = diagnostics.receivedParity;
    tx[12] = diagnostics.expectedParity;
    tx[13] = diagnostics.rawLength;
    for (size_t i = 0; i < sizeof(diagnostics.raw); ++i)
        tx[14 + i] = diagnostics.raw[i];
    writeU32Be(tx + 19, diagnostics.data);
    writeU32Be(tx + 23, diagnostics.wireFrames);
    writeU32Be(tx + 27, diagnostics.busyReplies);
    writeU32Be(tx + 31, diagnostics.targetFaults);
    writeU32Be(tx + 35, diagnostics.parityErrors);
    writeU32Be(tx + 39, diagnostics.timeouts);
    return {kDiagnosticsReplyLen, Status::Ok};
}

// Identity reply: 82 0d 04 <maj> <min> <type> 00 (7 bytes).
Result buildIdentity(uint8_t* tx)
{
    tx[0] = kReplyPrefix;
    tx[1] = kFamilyControl;
    tx[2] = 0x04;
    tx[3] = kFirmwareMajor;
    tx[4] = kFirmwareMinor;
    tx[5] = kProgrammerTypeLinkE;
    tx[6] = 0x00;
    return {7, Status::Ok};
}

bool classifyChip(uint32_t chipId, uint8_t& family)
{
    switch ((chipId >> 20) & 0x0fffu)
    {
        case 0x002:
        case 0x004:
        case 0x005:
        case 0x006:
        case 0x007: family = kChipFamilyV00x; return true;
        case 0x003: family = kChipFamilyV003; return true;
        case 0x033:
        case 0x035: family = kChipFamilyX03x; return true;
        case 0x103: family = kChipFamilyL103; return true;
        case 0x203:
        case 0x208: family = kChipFamilyV20x; return true;
        case 0x205: family = kChipFamilyV205; return true;
        case 0x250: family = kChipFamilyV10x; return true;
        case 0x303:
        case 0x305:
        case 0x307: family = kChipFamilyV30x; return true;
        case 0x317: family = kChipFamilyV317; return true;
        case 0x415:
        case 0x416:
        case 0x417: family = kChipFamilyH41x; return true;
        // CH58x/CH59x BLE parts. A genuine WCH-LinkE reports CH585 as the CH59x
        // family (wlink lib.rs), which probe-rs 0.32 knows; the older V4A
        // CH581-583 keep the CH58x code.
        case 0x810:
        case 0x820:
        case 0x830: family = kChipFamilyCh58x; return true;
        case 0x840:
        case 0x910:
        case 0x920:
        case 0x930: family = kChipFamilyCh59x; return true;
        case 0x641: family = kChipFamilyCh641; return true;
        case 0x643: family = kChipFamilyCh643; return true;
        default: return false;
    }
}

// CH5xx parts (CH57x/CH58x/CH59x) leave DMI 0x7f unimplemented (reads 0). Like
// minichlink, synthesize the identity from the R8_CHIP_ID byte at 0x40001041,
// read through the program buffer with x8 as scratch. x8 is saved first and
// restored on every path, because the hart may be halted inside live firmware.
constexpr uint8_t kDmData0 = 0x04;
constexpr uint8_t kDmAbstractCs = 0x16;
constexpr uint8_t kDmCommand = 0x17;
constexpr uint8_t kDmAbstractAuto = 0x18;
constexpr uint8_t kDmProgBuf0 = 0x20;
constexpr uint8_t kDmProgBuf1 = 0x21;
constexpr uint32_t kAbstractCsBusy = 1u << 12;
constexpr uint32_t kAbstractCsCmdErr = 7u << 8;
constexpr uint32_t kCmdReadX8 = 0x00221008;      // x8 -> DATA0
constexpr uint32_t kCmdWriteX8 = 0x00231008;     // DATA0 -> x8
constexpr uint32_t kCmdWriteX8Exec = 0x00271008; // DATA0 -> x8, then progbuf
constexpr uint32_t kInsnLbuX8 = 0x00044403;      // lbu x8, 0(x8)
constexpr uint32_t kInsnEbreak = 0x00100073;
constexpr uint32_t kCh5xxChipIdAddr = 0x40001041;
constexpr int kAbstractPollLimit = 32;

bool runAbstract(IDmi& port, uint32_t command)
{
    if (port.writeDmi(kDmCommand, command) != DmiStatus::Ok) return false;
    for (int i = 0; i < kAbstractPollLimit; ++i)
    {
        uint32_t cs = 0;
        if (port.readDmi(kDmAbstractCs, cs) != DmiStatus::Ok) return false;
        if (cs & kAbstractCsBusy) continue;
        return (cs & kAbstractCsCmdErr) == 0;
    }
    return false;
}

bool readCh5xxChipId(IDmi& port, uint32_t& chipId)
{
    port.writeDmi(kDmAbstractCs, kAbstractCsCmdErr); // clear stale cmderr
    port.writeDmi(kDmAbstractAuto, 0);

    uint32_t savedX8 = 0;
    if (!runAbstract(port, kCmdReadX8) ||
        port.readDmi(kDmData0, savedX8) != DmiStatus::Ok)
        return false; // x8 untouched

    uint32_t rawByte = 0;
    const bool ok =
        port.writeDmi(kDmProgBuf0, kInsnLbuX8) == DmiStatus::Ok &&
        port.writeDmi(kDmProgBuf1, kInsnEbreak) == DmiStatus::Ok &&
        port.writeDmi(kDmData0, kCh5xxChipIdAddr) == DmiStatus::Ok &&
        runAbstract(port, kCmdWriteX8Exec) &&
        runAbstract(port, kCmdReadX8) &&
        port.readDmi(kDmData0, rawByte) == DmiStatus::Ok;

    // Always restore x8, after clearing any cmderr that would block the command.
    port.writeDmi(kDmAbstractCs, kAbstractCsCmdErr);
    const bool restored =
        port.writeDmi(kDmData0, savedX8) == DmiStatus::Ok &&
        runAbstract(port, kCmdWriteX8);

    if (!ok || !restored || (rawByte & 0xffu) == 0) return false;
    chipId = (rawByte & 0xffu) << 24;
    return true;
}

Result buildConnectReply(uint8_t* tx, uint8_t family, uint32_t chipId)
{
    tx[0] = kReplyPrefix;
    tx[1] = kFamilyControl;
    tx[2] = 0x05;
    tx[3] = family;
    writeU32Be(tx + 4, chipId);
    return {8, Status::Ok};
}

Result buildConnectError(uint8_t* tx)
{
    // WCH-Link failure framing recognized by minichlink's retry path and by
    // probe-rs's / wlink's protocol-error parser.
    tx[0] = kCmdPrefix;
    tx[1] = 0x55;
    tx[2] = 0x01;
    tx[3] = 0x01;
    return {4, Status::TargetUnavailable};
}

size_t writeFastProgramAck(uint8_t* tx, size_t txCapacity, bool ok)
{
    if (tx == nullptr || txCapacity < 4) return 0;
    tx[0] = 0x41;
    tx[1] = 0x01;
    tx[2] = 0x01;
    tx[3] = ok ? 0x04 : 0x05;
    return 4;
}

} // namespace

void Core::init(DutPowerSwitch switchDutOn)
{
    switchDutOn_ = switchDutOn;
    connected_ = false;
    chipFamily_ = 0;
    hintFamily_ = 0;
    chipId_ = 0;
    bulkMode_ = BulkMode::Idle;
    flashOpLoaded_ = false;
    verifyFlash_ = false;
    seqActive_ = false;
    bulkError_ = false;
    writeAddr_ = 0;
    writeRemaining_ = 0;
    flashOpBytes_ = 0;
    chunkExpected_ = 0;
    chunkReceived_ = 0;
    chunkSum_ = 0;
    readAddr_ = 0;
    readRemaining_ = 0;
    savedSeqRegs_ = {0, 0, 0, 0, false};
    wordFill_ = 0;
    for (uint8_t& b : wordBuf_) b = 0;
}

void Core::clearBulkState(IDmi& port)
{
    if (seqActive_)
    {
        RiscvDebug::endSequentialAccess(port, &savedSeqRegs_);
        seqActive_ = false;
    }
    savedSeqRegs_.valid = false;
    bulkMode_ = BulkMode::Idle;
    verifyFlash_ = false;
    bulkError_ = false;
    flashOpBytes_ = 0;
    chunkExpected_ = 0;
    chunkReceived_ = 0;
    chunkSum_ = 0;
    wordFill_ = 0;
}

void Core::reset(IDmi& port)
{
    clearBulkState(port);
    flashOpLoaded_ = false;
    chipFamily_ = 0;
    hintFamily_ = 0;
    chipId_ = 0;
    writeAddr_ = 0;
    writeRemaining_ = 0;
    readAddr_ = 0;
    readRemaining_ = 0;
    if (connected_) port.disconnect();
    connected_ = false;
}

bool Core::streamWord(IDmi& port, uint32_t baseAddr, uint32_t word)
{
    if (bulkError_) return false;
    if (!seqActive_)
    {
        if (!RiscvDebug::beginSequentialWrite(port, baseAddr, word))
        {
            bulkError_ = true;
            return false;
        }
        seqActive_ = true;
        return true;
    }
    if (!RiscvDebug::writeSequentialWord(port, word))
    {
        seqActive_ = false;
        bulkError_ = true;
        return false;
    }
    return true;
}

bool Core::flushPartialWord(IDmi& port, uint32_t baseAddr, bool accumulateSum)
{
    if (wordFill_ == 0) return !bulkError_;
    while (wordFill_ < 4) wordBuf_[wordFill_++] = 0xff;
    const uint32_t word = readU32Le(wordBuf_);
    wordFill_ = 0;
    if (accumulateSum) chunkSum_ += word;
    return streamWord(port, baseAddr, word);
}

bool Core::runCurrentFlashChunk(IDmi& port)
{
    const uint8_t family = chipFamily_ ? chipFamily_ : hintFamily_;
    RamProfile profile{};
    if (!findRamProfile(family, profile))
    {
        clearBulkState(port);
        return false;
    }

    flushPartialWord(port, profile.dataAddr, true);

    // Pad the trailing partial flash page in target DATA_BUF with 0xFF so
    // page-rounded fast programming never reads stale bytes from a previous chunk.
    const uint32_t wordsWritten = (chunkReceived_ + 3u) / 4u;
    const uint32_t bytesPaddedToPage =
        ((chunkReceived_ + profile.pageSize - 1u) / profile.pageSize) *
        profile.pageSize;
    const uint32_t pageWords = bytesPaddedToPage / 4u;
    for (uint32_t w = wordsWritten; w < pageWords && !bulkError_; ++w)
    {
        if (profile.checksumIncludesPagePadding) chunkSum_ += 0xffffffffu;
        streamWord(port, profile.dataAddr, 0xffffffffu);
    }

    if (seqActive_)
    {
        if (!RiscvDebug::endSequentialAccess(port)) bulkError_ = true;
        seqActive_ = false;
    }

    bool ok = !bulkError_;
    if (ok && verifyFlash_)
        ok = RiscvDebug::writeWord(port, profile.checksumAddr, chunkSum_);

    if (ok)
    {
        uint32_t flags = kFlashOpUnlock | kFlashOpPageErase | kFlashOpProgram;
        if (verifyFlash_) flags |= kFlashOpVerify;
        uint32_t resultA0 = 0xffu;
        ok = RiscvDebug::executeRamFunction(port,
                                            profile.codeAddr,
                                            profile.stackPointer,
                                            flags,
                                            writeAddr_,
                                            chunkReceived_,
                                            resultA0) &&
             resultA0 == 0u;
    }

    writeAddr_ += chunkReceived_;
    writeRemaining_ = (chunkReceived_ <= writeRemaining_)
                          ? (writeRemaining_ - chunkReceived_)
                          : 0u;
    chunkReceived_ = 0;
    chunkSum_ = 0;
    wordFill_ = 0;
    bulkError_ = false;

    if (writeRemaining_ > 0 && ok)
    {
        chunkExpected_ = writeRemaining_ < profile.writePackSize
                             ? writeRemaining_
                             : profile.writePackSize;
    }
    else
    {
        chunkExpected_ = 0;
        bulkMode_ = ok ? BulkMode::FlashReady : BulkMode::Idle;
    }
    return ok;
}

size_t Core::processDataPacket(IDmi& port, const uint8_t* rx, size_t rxLength,
                               uint8_t* tx, size_t txCapacity)
{
    if (rx == nullptr || rxLength == 0) return 0;

    const uint8_t family = chipFamily_ ? chipFamily_ : hintFamily_;
    RamProfile profile{};
    if (!findRamProfile(family, profile))
    {
        if (bulkMode_ == BulkMode::ReceiveFlashOp) bulkError_ = true;
        if (bulkMode_ == BulkMode::WriteFlash)
            return writeFastProgramAck(tx, txCapacity, false);
        return 0;
    }

    if (bulkMode_ == BulkMode::ReceiveFlashOp)
    {
        const uint32_t maxCodeBytes = profile.dataAddr - profile.codeAddr;
        for (size_t i = 0; i < rxLength; ++i)
        {
            if (flashOpBytes_ >= maxCodeBytes)
            {
                bulkError_ = true;
                break;
            }
            wordBuf_[wordFill_++] = rx[i];
            ++flashOpBytes_;
            if (wordFill_ == 4)
            {
                const uint32_t word = readU32Le(wordBuf_);
                wordFill_ = 0;
                streamWord(port, profile.codeAddr, word);
            }
        }
        if (seqActive_ && !bulkError_ && !RiscvDebug::waitAbstract(port))
        {
            RiscvDebug::endSequentialAccess(port);
            seqActive_ = false;
            bulkError_ = true;
        }
        return 0;
    }

    if (bulkMode_ == BulkMode::WriteFlash)
    {
        if (chunkExpected_ == 0)
            return writeFastProgramAck(tx, txCapacity, false);

        size_t offset = 0;
        while (offset < rxLength && chunkReceived_ < chunkExpected_)
        {
            wordBuf_[wordFill_++] = rx[offset++];
            ++chunkReceived_;
            if (wordFill_ == 4)
            {
                const uint32_t word = readU32Le(wordBuf_);
                wordFill_ = 0;
                chunkSum_ += word;
                streamWord(port, profile.dataAddr, word);
            }
        }

        if (chunkReceived_ >= chunkExpected_)
        {
            const bool ok = runCurrentFlashChunk(port);
            return writeFastProgramAck(tx, txCapacity, ok);
        }
        if (seqActive_ && !bulkError_ && !RiscvDebug::waitAbstract(port))
        {
            RiscvDebug::endSequentialAccess(port);
            seqActive_ = false;
            bulkError_ = true;
        }
        return 0;
    }

    return 0;
}

size_t Core::nextDataReply(IDmi& port, uint8_t* tx, size_t txCapacity)
{
    if (bulkMode_ != BulkMode::ReadMemory || tx == nullptr || txCapacity < 4)
        return 0;

    if (readRemaining_ == 0)
    {
        clearBulkState(port);
        return 0;
    }

    size_t maxBytes = txCapacity > kPacketSize ? kPacketSize : txCapacity;
    maxBytes &= ~static_cast<size_t>(3u);
    size_t produced = 0;

    while (produced + 4 <= maxBytes && readRemaining_ >= 4)
    {
        const bool last = (readRemaining_ == 4);
        uint32_t word = 0;
        if (!RiscvDebug::readSequentialWord(port, word, last))
        {
            RiscvDebug::endSequentialAccess(port, &savedSeqRegs_);
            seqActive_ = false;
            readRemaining_ = 0;
            bulkMode_ = BulkMode::Idle;
            return produced;
        }
        // wlink reverses every 4-byte chunk read from EP2 IN (operations.rs).
        writeU32Be(tx + produced, word);
        produced += 4;
        readRemaining_ -= 4;
        if (last)
        {
            RiscvDebug::endSequentialAccess(port, &savedSeqRegs_);
            seqActive_ = false;
            bulkMode_ = BulkMode::Idle;
        }
    }

    // Verify abstractcs once per 64-byte packet (16 words) before shipping the
    // slice to the host: catches bus/cmderr promptly without doubling wire DMI.
    if (seqActive_ && !RiscvDebug::waitAbstract(port))
    {
        RiscvDebug::endSequentialAccess(port, &savedSeqRegs_);
        seqActive_ = false;
        readRemaining_ = 0;
        bulkMode_ = BulkMode::Idle;
        return 0;
    }

    return produced;
}

Result Core::processPacket(IDmi& port, const uint8_t* rx, size_t rxLength,
                           uint8_t* tx, size_t txCapacity)
{
    if (tx == nullptr || txCapacity < 4)
        return {0, Status::UnsupportedCommand};

    // Four bytes are enough for a bounded error reply; command replies need nine.
    if (rx == nullptr || txCapacity < kDmiReplyLen ||
        rxLength < 2 || rx[0] != kCmdPrefix)
        return ack(tx, 0x00, Status::UnsupportedCommand);

    // Never leave DATA0 autoexec active across an unrelated EP1 command.
    if (seqActive_ &&
        !(rx[1] == kFamilyProgram && rxLength >= 4 &&
          (rx[3] == kProgCommitFlashOp || rx[3] == kProgCommitFlashOpV103)))
    {
        clearBulkState(port);
    }

    switch (rx[1])
    {
        case kFamilyWriteRegion:
        {
            // 81 01 08 <start_addr:be> <len:be>
            if (rxLength < 11)
                return ack(tx, kFamilyWriteRegion, Status::TruncatedCommand);
            clearBulkState(port);
            writeAddr_ = readU32Be(rx + 3);
            writeRemaining_ = readU32Be(rx + 7);
            return ack(tx, kFamilyWriteRegion, Status::Ok);
        }

        case kFamilyReadRegion:
        {
            // 81 03 08 <start_addr:be> <len:be>
            if (rxLength < 11)
                return ack(tx, kFamilyReadRegion, Status::TruncatedCommand);
            clearBulkState(port);
            readAddr_ = readU32Be(rx + 3);
            readRemaining_ = (readU32Be(rx + 7) + 3u) & ~3u;
            return ack(tx, kFamilyReadRegion, Status::Ok);
        }

        case kFamilyProgram:
        {
            if (rxLength < 4)
                return ack(tx, kFamilyProgram, Status::TruncatedCommand);

            const uint8_t op = rx[3];
            const uint8_t family = chipFamily_ ? chipFamily_ : hintFamily_;
            RamProfile profile{};
            const bool hasProfile = findRamProfile(family, profile);

            switch (op)
            {
                case kProgPrepare:
                    return replyByte(tx, kFamilyProgram, op, Status::Ok);

                case kProgWriteFlashOp:
                    clearBulkState(port);
                    flashOpLoaded_ = false;
                    if (!hasProfile)
                        return buildConnectError(tx);
                    bulkMode_ = BulkMode::ReceiveFlashOp;
                    return replyByte(tx, kFamilyProgram, op, Status::Ok);

                case kProgCommitFlashOp:
                case kProgCommitFlashOpV103:
                {
                    if (bulkMode_ != BulkMode::ReceiveFlashOp || !hasProfile)
                        return replyByte(tx, kFamilyProgram, 0x00, Status::TargetUnavailable);

                    const uint32_t maxCodeBytes = profile.dataAddr - profile.codeAddr;
                    const uint32_t paddedBytes = (flashOpBytes_ + 3u) & ~3u;
                    if (flashOpBytes_ == 0 || paddedBytes > maxCodeBytes)
                        bulkError_ = true;

                    flushPartialWord(port, profile.codeAddr, false);
                    if (seqActive_)
                    {
                        if (!RiscvDebug::endSequentialAccess(port))
                            bulkError_ = true;
                        seqActive_ = false;
                    }

                    bool ok = !bulkError_;
                    if (ok)
                    {
                        uint32_t resultA0 = 0xffu;
                        ok = RiscvDebug::executeRamFunction(port,
                                                            profile.codeAddr,
                                                            profile.stackPointer,
                                                            kFlashOpUnlock,
                                                            0,
                                                            0,
                                                            resultA0) &&
                             resultA0 == 0u;
                    }

                    bulkError_ = false;
                    flashOpBytes_ = 0;
                    wordFill_ = 0;
                    if (!ok)
                    {
                        bulkMode_ = BulkMode::Idle;
                        flashOpLoaded_ = false;
                        return replyByte(tx, kFamilyProgram, 0x00, Status::TargetUnavailable);
                    }

                    flashOpLoaded_ = true;
                    bulkMode_ = BulkMode::FlashReady;
                    return replyByte(tx, kFamilyProgram, op, Status::Ok);
                }

                case kProgWriteFlash:
                case kProgWriteFlashVerify:
                {
                    if (!flashOpLoaded_ || !hasProfile || writeRemaining_ == 0 ||
                        (writeAddr_ & 3u) != 0)
                        return buildConnectError(tx);

                    clearBulkState(port);
                    verifyFlash_ = (op == kProgWriteFlashVerify);
                    bulkMode_ = BulkMode::WriteFlash;
                    chunkExpected_ = writeRemaining_ < profile.writePackSize
                                         ? writeRemaining_
                                         : profile.writePackSize;
                    return replyByte(tx, kFamilyProgram, op, Status::Ok);
                }

                case kProgEraseFlash:
                {
                    clearBulkState(port);
                    if (!hasProfile) return buildConnectError(tx);
                    bool ok = false;
                    if (flashOpLoaded_)
                    {
                        uint32_t resultA0 = 0xffu;
                        ok = RiscvDebug::executeRamFunction(port,
                                                            profile.codeAddr,
                                                            profile.stackPointer,
                                                            kFlashOpUnlock | kFlashOpMassErase,
                                                            0,
                                                            0,
                                                            resultA0) &&
                             resultA0 == 0u;
                    }
                    else if (connected_ && profile.hasFpec)
                    {
                        ok = RiscvDebug::massEraseFpec(port);
                    }
                    if (!ok) return buildConnectError(tx);
                    return replyByte(tx, kFamilyProgram, op, Status::Ok);
                }

                case kProgEnd:
                    clearBulkState(port);
                    flashOpLoaded_ = false;
                    return replyByte(tx, kFamilyProgram, op, Status::Ok);

                case kProgReadMemory:
                {
                    clearBulkState(port);
                    if (readRemaining_ == 0)
                        return replyByte(tx, kFamilyProgram, op, Status::Ok);
                    if ((readAddr_ & 3u) != 0 ||
                        !RiscvDebug::beginSequentialRead(port, readAddr_, &savedSeqRegs_))
                    {
                        readRemaining_ = 0;
                        return buildConnectError(tx);
                    }
                    seqActive_ = true;
                    bulkMode_ = BulkMode::ReadMemory;
                    return replyByte(tx, kFamilyProgram, op, Status::Ok);
                }

                default:
                    return ack(tx, kFamilyProgram, Status::UnsupportedCommand);
            }
        }

        case kFamilyConfig:
        {
            if (rxLength < 4)
                return ack(tx, kFamilyConfig, Status::TruncatedCommand);

            const uint8_t family = chipFamily_ ? chipFamily_ : hintFamily_;
            RamProfile profile{};
            const bool fpecTarget =
                connected_ && findRamProfile(family, profile) && profile.hasFpec;

            switch (rx[3])
            {
                case kCfgCheckReadProtect:
                {
                    uint32_t obr = 0;
                    if (!fpecTarget || !RiscvDebug::readWord(port, kFlashObrAddr, obr))
                        return buildConnectError(tx);
                    const bool isProtected = (obr & kFlashObrRdprtBit) != 0;
                    return replyByte(tx, kFamilyConfig,
                                     isProtected ? kFlagReadProtected : kFlagReadUnprotected,
                                     Status::Ok);
                }

                case kCfgCheckWriteProtect:
                {
                    uint32_t wpr = 0xffffffffu;
                    if (!fpecTarget || !RiscvDebug::readWord(port, kFlashWprAddr, wpr))
                        return buildConnectError(tx);
                    const bool isProtected = (wpr != 0xffffffffu);
                    return replyByte(tx, kFamilyConfig,
                                     isProtected ? kFlagWriteProtected : kFlagWriteUnprotected,
                                     Status::Ok);
                }

                default:
                    return buildConnectError(tx);
            }
        }

        case kFamilyDmi:
        {
            // 81 08 06 <reg> <d3 d2 d1 d0> <op>
            if (rxLength < kDmiReplyLen)
            {
                // Bounded error reply without touching the wire on a malformed op.
                writeDmiReply(tx, 0x00, 0, kStatusError);
                return {kDmiReplyLen, Status::TruncatedCommand};
            }
            const uint8_t reg = rx[3];
            const uint32_t data = readU32Be(rx + 4);
            const uint8_t op = rx[8];

            if (op == kDmiOpRead)
            {
                uint32_t value = 0;
                const DmiStatus st = port.readDmi(reg, value);
                writeDmiReply(tx, reg, value, statusByte(st));
                return {kDmiReplyLen, Status::Ok};
            }
            if (op == kDmiOpWrite)
            {
                // Resuming or resetting the hart invalidates any target-RAM
                // flash_op stub because user firmware may overwrite SRAM.
                if (reg == 0x10u && (data & ((1u << 30) | (1u << 1))) != 0)
                    flashOpLoaded_ = false;
                const DmiStatus st = port.writeDmi(reg, data);
                // Echo the written data back, as a genuine LinkE does.
                writeDmiReply(tx, reg, data, statusByte(st));
                return {kDmiReplyLen, Status::Ok};
            }
            writeDmiReply(tx, reg, 0, kStatusError);
            return {kDmiReplyLen, Status::UnsupportedCommand};
        }

        case kFamilySpeed:
            // 81 0c 02 <family> <speed>: wlink checks payload[0] == 0x01 (true).
            if (rxLength >= 4) hintFamily_ = rx[3];
            return replyByte(tx, kFamilySpeed, 0x01, Status::Ok);

        case kFamilyReset:
        {
            // 81 0b 01 <mode>: 0x01 Soft, 0x02 Chip (halt), 0x03 Normal.
            clearBulkState(port);
            flashOpLoaded_ = false;
            if (connected_ && rxLength >= 4)
            {
                bool ok = true;
                if (rx[3] == kResetChip)
                    ok = RiscvDebug::resetAndHalt(port);
                else if (rx[3] == kResetSoft || rx[3] == kResetNormal)
                    ok = RiscvDebug::resetAndRun(port);
                if (!ok) return buildConnectError(tx);
            }
            return ack(tx, kFamilyReset, Status::Ok);
        }

        case kFamilyChipInfo:
        {
            // 81 11 01 <family>: returns 20 raw bytes (not 0x82-framed), matching
            // wlink's ESignature::from_raw: FLACAP, UID1, UID2, UID3, ChipID.
            if (txCapacity < kChipInfoReplyLen)
                return ack(tx, kFamilyChipInfo, Status::UnsupportedCommand);

            uint32_t flacap = 0;
            uint32_t uid1 = 0;
            uint32_t uid2 = 0;
            uint32_t uid3 = 0;
            if (!connected_ ||
                !RiscvDebug::readWord(port, kEsigFlacapAddr, flacap) ||
                !RiscvDebug::readWord(port, kEsigUid1Addr, uid1) ||
                !RiscvDebug::readWord(port, kEsigUid2Addr, uid2) ||
                !RiscvDebug::readWord(port, kEsigUid3Addr, uid3))
                return buildConnectError(tx);

            writeU32Be(tx + 0, flacap);
            writeU32Be(tx + 4, uid1);
            writeU32Be(tx + 8, uid2);
            writeU32Be(tx + 12, uid3);
            writeU32Be(tx + 16, chipId_);
            return {kChipInfoReplyLen, Status::Ok};
        }

        case kFamilyDiagnostics:
            if (rxLength < 4)
                return ack(tx, kFamilyDiagnostics, Status::TruncatedCommand);
            if (rx[3] == kDiagClear)
            {
                port.clearDiagnostics();
                return ack(tx, kFamilyDiagnostics, Status::Ok);
            }
            if (rx[3] == kDiagQuery && txCapacity >= kDiagnosticsReplyLen)
                return buildDiagnostics(port, tx);
            return ack(tx, kFamilyDiagnostics, Status::UnsupportedCommand);

        case kFamilyControl:
        {
            if (rxLength < 4)
                return ack(tx, kFamilyControl, Status::TruncatedCommand);

            switch (rx[3])
            {
                case kCtrlIdentify:
                    // Reset probe-side session state and report version/type.
                    reset(port);
                    return buildIdentity(tx);

                case kCtrlConnect:
                {
                    clearBulkState(port);
                    flashOpLoaded_ = false;
                    connected_ = port.connect();
                    uint32_t chipId = 0;
                    uint8_t family = 0;
                    bool identified = connected_ &&
                        port.readDmi(kDmiChipId, chipId) == DmiStatus::Ok;
                    if (identified && chipId == 0)
                        identified = readCh5xxChipId(port, chipId);
                    if (!identified || !classifyChip(chipId, family))
                    {
                        if (connected_) port.disconnect();
                        connected_ = false;
                        chipFamily_ = 0;
                        chipId_ = 0;
                        return buildConnectError(tx);
                    }
                    chipFamily_ = family;
                    chipId_ = chipId;
                    // Start the post-attach capture from a known clean point; if
                    // attachment itself fails, its evidence remains available.
                    port.clearDiagnostics();
                    return buildConnectReply(tx, family, chipId);
                }

                case kCtrlGetRomRamSplit:
                {
                    uint32_t obr = 0;
                    uint8_t split = 0;
                    if (connected_ && RiscvDebug::readWord(port, kFlashObrAddr, obr))
                        split = static_cast<uint8_t>((obr >> 8) & 0x03u);
                    return replyByte(tx, kFamilyControl, split, Status::Ok);
                }

                case kCtrlStop:
                    reset(port);
                    return ack(tx, kFamilyControl, Status::Ok);

                case kCtrlPower3v3On:
                case kCtrlPower3v3Off:
                    if (!switchDutOn_)
                        return ack(tx, kFamilyControl, Status::UnsupportedCommand);
                    // Park the physical link even if a caller issued raw DMI
                    // without first establishing a tracked connect session.
                    clearBulkState(port);
                    flashOpLoaded_ = false;
                    port.disconnect();
                    connected_ = false;
                    chipFamily_ = 0;
                    chipId_ = 0;
                    switchDutOn_(rx[3] == kCtrlPower3v3On);
                    return ack(tx, kFamilyControl, Status::Ok);

                case kCtrlHold:
                case kCtrlResetLow:
                    // Recovery acks; the physical recovery policy lives in the
                    // port/target layer once the wire engine exists.
                    return ack(tx, kFamilyControl, Status::Ok);

                default:
                    return ack(tx, kFamilyControl, Status::UnsupportedCommand);
            }
        }

        default:
            return ack(tx, rx[1], Status::UnsupportedCommand);
    }
}

} // namespace WchLink
