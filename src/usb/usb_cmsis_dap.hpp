#pragma once

#include <stddef.h>
#include <stdint.h>

#include "ch32_sdk.hpp"
#include "swd/cmsis_dap.hpp"

class UartBridge;

// Interrupt-driven CH32X035 USBFS transport. Interface 0 carries CMSIS-DAP v2
// on EP1/EP2 (64-byte Full-Speed bulk frames reassembled into up to 512-byte
// logical CMSIS-DAP commands with 2-deep RX/TX pipelining). A non-null UART
// pointer adds CDC ACM interfaces 1/2.
class UsbCmsisDap
{
public:
    static constexpr size_t kUsbPacketSize = 64;
    static constexpr size_t kPacketSize = CmsisDap::kPacketSize;
    static constexpr uint8_t kPacketCount = CmsisDap::kPacketCount;

    void init(UartBridge* uart = nullptr);
    bool configured() const { return configured_; }

    // CDC bridge orchestration lives here: main moves complete CDC OUT packets
    // into UART TX, while the system tick requests a UART RX drain in the USB
    // IRQ. Each completed CDC IN transfer immediately queues the next packet.
    // Returns true when the activity LED should be refreshed.
    bool pollCdc();
#ifdef UART_BRIDGE
    // Defers the actual UART RX read and CDC IN submission to USBFS_IRQHandler.
    void requestUartRxDrain();
#endif

    // Pops the next complete logical CMSIS-DAP command when a TX slot is
    // available for its response. Re-arms EP1 OUT if the RX queue was full.
    bool takeNextPacket(uint8_t* destination, size_t& length);

    // Reports a USB/session reset or an abandoned CMSIS-DAP reply.
    bool takeSessionReset();

    // Enqueues a logical CMSIS-DAP response (up to kPacketSize bytes) on EP2
    // IN as 64-byte USBFS bulk packets (+ trailing ZLP if < kPacketSize and
    // multiple of 64). A zero-length reply is ignored without stalling EP1.
    bool finish(const uint8_t* response, size_t length);

    void onIrq();
    static void handleIrq() { if (self_) self_->onIrq(); }

private:
    void endpointInit();
    void resetCmsisDapEndpoints(bool resetOutToggle, bool resetInToggle);
#ifdef UART_BRIDGE
    void resetCdcEndpoints(bool resetOutToggle, bool resetInToggle);
    // Called only from USBFS_IRQHandler, which serializes CDC endpoint state.
    bool queueCdcInFromIrq();
    void releaseControlOutBarrier();
#endif
    void handleSetup();
    void handleEp0In();
#ifdef UART_BRIDGE
    void handleEp0Out();
#endif
    void busReset();
    void armOut();
    void queueTxChunkLocked();

    alignas(4) uint8_t ep0_[kUsbPacketSize];
    alignas(4) uint8_t ep1Out_[kUsbPacketSize];
    alignas(4) uint8_t ep2In_[kUsbPacketSize];
#ifdef UART_BRIDGE
    alignas(4) uint8_t ep5Notify_[8];
    alignas(4) uint8_t ep6Out_[kUsbPacketSize];
    alignas(4) uint8_t ep7In_[kUsbPacketSize];
#endif

    alignas(4) uint8_t rxSlots_[kPacketCount][kPacketSize];
    uint16_t rxLengths_[kPacketCount] = {};
    alignas(4) uint8_t txSlots_[kPacketCount][kPacketSize];
    uint16_t txLengths_[kPacketCount] = {};

    UartBridge* uart_ = nullptr;

    const uint8_t* descriptorCursor_ = nullptr;
    uint16_t setupLength_ = 0;
    uint8_t setupRequestType_ = 0;
    uint8_t setupRequest_ = 0;
    uint16_t setupValue_ = 0;
    uint16_t setupIndex_ = 0;

    volatile uint8_t rxReadIdx_ = 0;
    volatile uint8_t rxWriteIdx_ = 0;
    volatile uint8_t rxCount_ = 0;
    volatile uint16_t rxWriteOffset_ = 0;
    volatile uint8_t txReadIdx_ = 0;
    volatile uint8_t txWriteIdx_ = 0;
    volatile uint8_t txCount_ = 0;
    volatile uint16_t txOffset_ = 0;
    volatile bool txNeedsZlp_ = false;
    volatile bool txBusy_ = false;
    volatile uint32_t txStartedMs_ = 0;
    volatile uint32_t sessionEpoch_ = 0;
    uint32_t activePacketEpoch_ = 0;
    volatile bool sessionResetPending_ = false;
#ifdef UART_BRIDGE
    volatile uint8_t cdcOutPendingLength_ = 0;
    volatile bool cdcOutPending_ = false;
    volatile bool cdcInBusy_ = false;
    volatile bool cdcInNeedsZlp_ = false;
    volatile bool cdcActivityPending_ = false;
    volatile bool uartRxDrainPending_ = false;
    volatile bool cdcStopPending_ = false;
    bool cdcLineCodingPending_ = false;
    volatile bool cdcSessionOpen_ = false;
    volatile bool controlOutStatusPending_ = false;
#endif
    volatile bool configured_ = false;
    uint8_t deviceAddress_ = 0;
    uint8_t deviceConfiguration_ = 0;
    volatile uint8_t sleepStatus_ = 0;

    static UsbCmsisDap* self_;
};
