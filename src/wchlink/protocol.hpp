#pragma once

#include <stddef.h>
#include <stdint.h>

#include "dmi_interface.hpp"
#include "riscv_debug.hpp"

// WCH-Link (minichlink -C linke / wlink / probe-rs) USB command & bulk-data
// decoder. Protocol documentation and byte-level test fixtures:
//   docs/wch-link-usb-protocol.md
//   tests/wch_link_fixtures.hpp
//
// Transport-independent: consumes EP1 OUT commands and EP2 OUT bulk payloads,
// producing EP1 IN replies and EP2 IN bulk responses. Never runs a wire
// transaction directly - it calls IDmi.
namespace WchLink
{

constexpr size_t kPacketSize = 64;

// Programmer type reported to minichlink / wlink. 0x12 (18) is decoded as
// WCH-LinkE (pgm-wch-linke.c:402).
constexpr uint8_t kProgrammerTypeLinkE = 0x12;

enum class Status : uint8_t
{
    Ok,                 // recognized command, handled.
    TruncatedCommand,   // command too short for its family; error reply emitted.
    UnsupportedCommand, // unrecognized command; safe ack emitted.
    TargetUnavailable,  // target absent, unreadable, or not recognized.
};

struct Result
{
    size_t responseLength = 0;
    Status status = Status::Ok;
};

// Session-owning command and bulk-data decoder.
//
// Must remain trivially default-constructible (no in-class member initializers)
// so the static firmware instance requires no C++ global constructor. Call
// init() before use.
class Core
{
public:
    using DutPowerSwitch = void (*)(bool on);

    void init(DutPowerSwitch switchDutOn = nullptr);

    // EP1 command/reply handler. Always produces a non-empty reply when
    // txCapacity >= 4.
    Result processPacket(IDmi& port,
                         const uint8_t* rx,
                         size_t rxLength,
                         uint8_t* tx,
                         size_t txCapacity = kPacketSize);

    // EP2 OUT bulk-data handler (WriteFlashOP blob or WriteFlash chunks).
    // Returns the EP2 IN reply length (0 when more OUT packets are expected;
    // 4 bytes for the per-chunk WriteFlash completion status).
    size_t processDataPacket(IDmi& port,
                             const uint8_t* rx,
                             size_t rxLength,
                             uint8_t* tx,
                             size_t txCapacity = kPacketSize);

    // EP2 IN bulk-read puller (Program::ReadMemory). Writes the next 1..64 byte
    // packet into tx and returns its length, or 0 when no bulk read is active.
    size_t nextDataReply(IDmi& port,
                         uint8_t* tx,
                         size_t txCapacity = kPacketSize);

    bool connected() const { return connected_; }
    bool bulkReadActive() const { return bulkMode_ == BulkMode::ReadMemory; }
    bool bulkWriteActive() const { return bulkMode_ == BulkMode::WriteFlash; }

    // Release any session: USB reset/suspend, or a fresh personality claim.
    void reset(IDmi& port);

private:
    enum class BulkMode : uint8_t
    {
        Idle,
        ReceiveFlashOp,
        FlashReady,
        WriteFlash,
        ReadMemory,
    };

    void clearBulkState(IDmi& port);
    bool streamWord(IDmi& port, uint32_t baseAddr, uint32_t word);
    bool flushPartialWord(IDmi& port, uint32_t baseAddr, bool accumulateSum);
    bool runCurrentFlashChunk(IDmi& port);

    DutPowerSwitch switchDutOn_;
    bool connected_;
    uint8_t chipFamily_;
    uint8_t hintFamily_;
    uint32_t chipId_;

    BulkMode bulkMode_;
    bool flashOpLoaded_;
    bool verifyFlash_;
    bool seqActive_;
    bool bulkError_;

    uint32_t writeAddr_;
    uint32_t writeRemaining_;
    uint32_t flashOpBytes_;
    uint32_t chunkExpected_;
    uint32_t chunkReceived_;
    uint32_t chunkSum_;

    uint32_t readAddr_;
    uint32_t readRemaining_;
    RiscvDebug::SavedSeqRegs savedSeqRegs_;

    uint8_t wordBuf_[4];
    uint8_t wordFill_;
};

} // namespace WchLink
