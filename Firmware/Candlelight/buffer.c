/*
    The MIT License
    Copyright (c) 2025 ElmueSoft / Hubert Denkmair
    https://netcult.ch/elmue/CANable Firmware Update
*/

// This acumulates 3 USB packets to be sent as a blob to the host
#define  DEBUG_TEST_BLOB    0

#include "buffer.h"
#include "error.h"
#include "control.h"
#include "system.h"
#include "utils.h"
#include "settings.h"
#include "usb_class.h"
#include "candlelight_def.h"
#include "can.h"

// ----- Globals
extern eUserFlags GLB_UserFlags[CHANNEL_COUNT];

// Global flag that enables the new ElmüSoft protocol for maximum USB throughput (Candlelight only).
// It is not possible to enable the ElmüSoft protocol only for an individual channel,
// because ElmüSoft uses different USB interfaces while Legacy routes all traffic through the first USB interface.
// To interpret the bytes of a USB packet, that was received from the host in usb_class.c, the protocol must be known.
bool GLB_ProtoElmue = false;

// Rx FIFO element in the FDCAN message RAM (same on STM32G4 and STM32G0): 18 words, 3 elements per FIFO
#define RX_ELEMENT_SIZE     (18U * 4U)
#define RX_FIFO0_ELEMENTS   3U

// ----- Class Instance
buf_class  buf_inst[CHANNEL_COUNT] = {0};

// ----- private enums
typedef enum
{
    STORE_OK,      // the frame has been stored in the Tx ring
    STORE_Invalid, // the frame is invalid and has been dropped (error has been reported)
    STORE_Full,    // the Tx ring is full: try again later
} eStore;

// ----- private ring buffer (USB IN)
typedef enum
{
    RING_Single,  // Elmue: one message per USB transfer
    RING_Blob,    // Elmue: several messages with kBlob header (ELM_DevFlagSendUsbBlobs)
    RING_Stream,  // Elmue: several messages without header   (ELM_DevFlagStreamUsb, opt-in)
    RING_Legacy,  // legacy GS protocol: one fix size frame per USB transfer
} eRingMode;

void      ring_reset  (kRing* r);
uint8_t*  ring_reserve(kRing* r, uint32_t size, kRingToken* tok);
void      ring_commit (kRing* r, const kRingToken* tok);
uint32_t  ring_take   (kRing* r, eRingMode mode, uint8_t** out);
bool      buf_put_copy(buf_class* usb_buf, const void* msg, uint32_t size);
bool      buf_put_rx  (uint8_t channel, uint32_t can_id, uint8_t flags, uint8_t dlc, uint32_t timestamp, const volatile uint8_t* data, uint32_t echo_id);

// ----- private Tx ring
void       txr_reset (kTxRing* t);
bool       txr_write (kTxRing* t, uint32_t id, uint8_t flags, uint8_t dlc, uint8_t marker, const uint8_t* data);
kTxRecord* txr_peek  (kTxRing* t);
void       txr_pop   (kTxRing* t, uint32_t epoch);
void       txr_make_header(uint8_t channel, const kTxRecord* rec, FDCAN_TxHeaderTypeDef* tx_header);
// ----- private Methods
void       buf_process_host (uint8_t channel, buf_class* usb_buf);
void       buf_process_can  (uint8_t channel, buf_class* can_buf);
eStore     buf_store_can_frame (uint8_t channel, uint8_t* can_frame);
void       buf_send_fake_echo  (uint8_t channel, FDCAN_TxHeaderTypeDef* tx_header, uint8_t* tx_data);
void       buf_send_fake_echo_rec(uint8_t channel, kTxRecord* rec);
void       buf_store_rx_packet_echo(uint8_t channel, FDCAN_RxHeaderTypeDef *rx_header, uint8_t *rx_data, uint32_t fake_echo);
buf_class* buf_get_inst_for_usb(uint8_t channel);

// public
void buf_init()
{
    for (int C=0; C<CHANNEL_COUNT; C++)
    {
        buf_clear_fifos(C, true, true);
        ring_reset(&buf_inst[C].ring);
    }
}

// public
void buf_clear_fifos(uint8_t channel, bool clear_can, bool clear_host)
{
    buf_class* inst = &buf_inst[channel];

    // Legacy protocol while the adapter is open (= Tx timeout in can_process()):
    // The Linux gs_usb driver frees a Tx slot only when it receives the echo of the packet and it allows only 10 slots.
    // Packets that are discarded without echo block these slots until the interface is closed,
    // and all further sending fails with "No buffer space available".
    // --> send the (fake) echo for each packet that is discarded.
    // When opening / closing the adapter the host resets its Tx slots itself --> no echo.
    // The ring is emptied by reading, not by txr_reset(), so a packet that the USB interrupt stores meanwhile is not lost without echo.
    if (clear_can && !GLB_ProtoElmue && can_is_open(channel))
    {
        kTxRecord* rec;
        uint32_t   epoch = inst->tx_ring.epoch;
        while ((rec = txr_peek(&inst->tx_ring)) != NULL)
        {
            buf_send_fake_echo_rec(channel, rec);
            txr_pop(&inst->tx_ring, epoch);
        }
    }
    else if (clear_can)
    {
        txr_reset(&inst->tx_ring);

        // Discard the frames from the host that are still waiting in the USB receive buffers.
        // Legacy routes all channels through interface 0 --> only if no channel is open anymore.
        if (GLB_ProtoElmue || !can_is_any_open())
            buf_out_discard(GLB_ProtoElmue ? channel : 0);
    }
        
    if (clear_host)
    {
        // Also discard a stale USB IN transfer that is still loaded in the endpoint.
        // Legacy routes all channels through interface 0 --> do not abort it (and do not discard the ring) while another channel is still using it.
        if (GLB_ProtoElmue || !can_is_any_open())
        {
            // First stop the transfer that reads from the ring, then reset the ring.
            // The reset invalidates all reservations of writers that have been interrupted meanwhile (epoch).
            USBD_AbortInTransfer(channel);
            ring_reset(&buf_get_inst_for_usb(channel)->ring);
        }
    }
}

// ---------------------------------------------------------------------------------------------------

// called approx 100 times in one millisecond from the main loop
void buf_process(uint8_t channel, uint32_t tick_now)
{
    buf_class* can_buf = &buf_inst[channel];
    buf_class* usb_buf = buf_get_inst_for_usb(channel);

    buf_process_can (channel, can_buf);
    buf_process_host(channel, usb_buf);

    // A frame has been sent to CAN bus --> store pending frames from the host and accept new frames again
    USBD_ResumeOutTransfer(channel);

    // The APP_xxx errors are deleted after sending them to the host.
    // They must be refreshed here, so the Rx + Tx LED stay ON permanently and show that there is a problem.
    // A full Tx ring is not an error: the USB OUT endpoint NAKs the host until there is space again (back-pressure).
    // APP_CanTxOverflow is only reported when a frame really had to be dropped (buf_store_tx_packet() from the CAN bridge).
    if (usb_buf->ring.full) error_assert(channel, APP_UsbInOverflow, false);
}

// called from the main loop
// Send the oldest committed message(s) of the ring buffer to the host.
// The data is sent directly from the ring buffer, nothing is copied (see ring_take()).
//   Elmue, no flag      : one message per transfer (as before)
//   Elmue, SendUsbBlobs : if more than one message is pending: kBlob header {frame_count, MSG_RxBlob} + messages (header is built in place in front of the messages)
//   Elmue, StreamUsb    : several messages without header (opt-in, not supported by current hosts), the ZLP is skipped if more data is pending
//   Legacy              : exactly one fix size frame per transfer
void buf_process_host(uint8_t channel, buf_class* usb_buf)
{
    if (usb_buf->TxBusy)
        return; // USB IN transfer to the host is still in progress

    eRingMode mode;
    if (!GLB_ProtoElmue)                                mode = RING_Legacy;
    else if (GLB_UserFlags[channel] & USR_StreamUsb)    mode = RING_Stream;
    else if (GLB_UserFlags[channel] & USR_SendBlobs)    mode = RING_Blob;
    else                                                mode = RING_Single;

    uint8_t* buf;
    uint32_t len = ring_take(&usb_buf->ring, mode, &buf);
    if (len == 0)
        return; // nothing to be sent

    if (mode == RING_Legacy)
    {
        // The legacy protocol is not intelligently designed. The timestamp is behind a fix 64 byte data array.
        // For CAN FD it sends ALWAYS 76 or 80 bytes over USB no matter how many bytes the frame really has.
        // In the ring the frame occupies 24 or 80 bytes (classic or FD). If timestamps are off the last 4 bytes are not sent.
        uint8_t frame_channel = buf[9]; // kHostFrameLegacy.channel
        if (frame_channel >= CHANNEL_COUNT || (GLB_UserFlags[frame_channel] & USR_Timestamp) == 0)
            len -= 4;
    }

    // USBD_SendInDataToHost needs a buffer that remains unchanged until the send process has finished:
    // The ring keeps the region reserved (inflight) until USB_IRQ_DataIn() has called buf_release_inflight().
    USBD_SendInDataToHost(channel, buf, len, mode == RING_Stream);
}

// called from the main loop
// send a host packet to CAN bus if the Tx ring has data
void buf_process_can(uint8_t channel, buf_class* can_buf)
{
    if (!can_is_tx_fifo_free(channel))
        return; // all 3 CAN Tx FIFO's are full
    
    // The record stays in the ring until it has been copied into the FDCAN message RAM (nothing is copied before)
    uint32_t   epoch = can_buf->tx_ring.epoch;
    kTxRecord* rec   = txr_peek(&can_buf->tx_ring);
    if (!rec)
        return; // nothing to be sent

    // ------------------------------

    // abort if the silent mode is enabled or bus is off.
    if (can_is_tx_allowed(channel) != FBK_Success)
    {
        error_assert(channel, APP_CanTxFail, true); // both LED ON

        // Legacy: the host must get an echo also for a dropped packet, otherwise its Tx slot stays blocked (see buf_clear_fifos())
        if (!GLB_ProtoElmue)
            buf_send_fake_echo_rec(channel, rec);

        txr_pop(&can_buf->tx_ring, epoch);
        return; // do not send the message
    }

    // The HAL reads the data in 32 bit words: the record data is 4 byte aligned and padded to a multiple of 4.
    // Remote frames have no data bytes in the record, but the HAL copies DataLength bytes anyway.
    static const uint32_t zero_data[16] = {0};
    uint8_t* tx_data = (rec->flags & TXR_Remote) ? (uint8_t*)zero_data : (uint8_t*)(rec + 1);

    FDCAN_TxHeaderTypeDef tx_header;
    txr_make_header(channel, rec, &tx_header);
    can_send_packet(channel, &tx_header, tx_data);
    // At this point the Tx packet is in the CAN Tx FIFO, but it has not yet been transmitted to CAN bus.

    if (GLB_ProtoElmue) // new ElmüSoft protocol
    {
        // The new ElmüSoft firmware sends an echo marker when the packet has REALLY been dispatched to CAN bus.
        // This is when HAL_FDCAN_GetTxEvent() received the Tx event.
        // Here is nothing to be sent now because the packet is in the Tx FIFO and may wait there eternally until an ACK is received.
    }
    else // legacy --> send fake echo
    {
        // The legacy Candlelight firmware sends a fake echo packet to the host after the packet was stored in the Tx FIFO.
        // An exactly identical packet with a new timestamp is immediately sent back to the host.
        // The host can recognize the echo packet because it has the same echo_id that he has put into the Tx packet.
        // But this echo is useless because it gives no information if the packet has really been sent to CAN bus or not.
        // If the packet stays a longer time in the Tx FIFO until an ACK is received, the echo has a wrong timestamp.
        // But to maintain backwards compatibility with legacy software, this design error is left unchanged.
        // If Linux cangen does not receive this fake echo, it stops sending after 10 USB OUT transfers
        // and throws a not understandable and misleading error message: "No buffer space available".
        
        buf_send_fake_echo(channel, &tx_header, tx_data);
    }

    txr_pop(&can_buf->tx_ring, epoch);
}

// private function, legacy protocol only
// Send an exact copy of the Tx packet back to the host as echo, with the echo_id the host has put into the Tx packet.
// tx_data must contain the data bytes of DataLength.
void buf_send_fake_echo(uint8_t channel, FDCAN_TxHeaderTypeDef* tx_header, uint8_t* tx_data)
{
    FDCAN_RxHeaderTypeDef rx_header;
    rx_header.Identifier          = tx_header->Identifier;
    rx_header.IdType              = tx_header->IdType;
    rx_header.RxFrameType         = tx_header->TxFrameType;
    rx_header.DataLength          = tx_header->DataLength;
    rx_header.ErrorStateIndicator = tx_header->ErrorStateIndicator;
    rx_header.BitRateSwitch       = tx_header->BitRateSwitch;
    rx_header.FDFormat            = tx_header->FDFormat;
    rx_header.RxTimestamp         = system_get_timestamp(); // 32 bit (the legacy fake echo has no hardware timestamp)

    buf_store_rx_packet_echo(channel, &rx_header, tx_data, tx_header->MessageMarker);
}

// private function, legacy protocol only
// Send the fake echo for a frame in the Tx ring that is discarded.
void buf_send_fake_echo_rec(uint8_t channel, kTxRecord* rec)
{
    static const uint32_t zero_data[16] = {0};
    FDCAN_TxHeaderTypeDef tx_header;
    txr_make_header(channel, rec, &tx_header);
    buf_send_fake_echo(channel, &tx_header, (rec->flags & TXR_Remote) ? (uint8_t*)zero_data : (uint8_t*)(rec + 1));
}

// private function
// Store the next frame of receive buffer k in the Tx ring.
// Called with interrupts disabled, from USB_IRQ_DataOut() and from the main loop.
// Returns false if the Tx ring is full.
static bool buf_out_step(uint8_t ep_channel, buf_class* usb_buf, int k)
{
    kOutBuf* out = &usb_buf->out[k];
    uint8_t* buf = usb_buf->from_host_buf[k];

    // Legacy routes all traffic though interface 0, the channel is in each frame
    uint8_t channel = GLB_ProtoElmue ? ep_channel : 0;

    if (!out->started)
    {
        out->started = true;
        out->offset  = 0;
        out->remain  = out->length > 0 ? 1 : 0; // a zero length transfer contains nothing

        kBlob* blob = (kBlob*)buf;
        if (GLB_ProtoElmue && out->length >= sizeof(kBlob) && blob->msg_type == MSG_TxBlob)
        {
            out->offset = sizeof(kBlob);
            out->remain = blob->frame_count;
        }
    }
    if (out->remain == 0)
        return true;

    uint8_t* frame = buf + out->offset;
    uint32_t size  = 0;
    if (GLB_ProtoElmue)
    {
        // Elmue: each frame starts with kHeader. It must be completely inside the received data.
        size = (out->offset + sizeof(kHeader) <= out->length) ? ((kHeader*)frame)->size : 0;
        if (size < sizeof(kHeader) || out->offset + size > out->length)
        {
            error_assert(channel, APP_CanTxFail, true); // both LED ON
            out->remain = 0;
            return true; // host has sent an invalid blob --> discard the rest
        }
    }

    switch (buf_store_can_frame(channel, frame))
    {
        case STORE_Full:
            return false; // try again later. The frame is not lost.
        case STORE_Invalid:
            out->remain = 0; // invalid frame --> discard the rest of the blob (as before)
            return true;
        default:
            out->offset += size;
            out->remain --;
            return true;
    }
}

// public function
// Store the pending frames from the USB receive buffers of this endpoint in the Tx ring, as many as fit, in the order of reception.
// Called from USB_IRQ_DataOut() and from the main loop (USBD_ResumeOutTransfer()).
// Returns true if no frames are pending anymore.
// The interrupts are disabled only while one frame is stored, so the USB interrupt is never blocked longer than a few microseconds.
bool buf_out_drain(uint8_t ep_channel)
{
    buf_class* usb_buf = &buf_inst[ep_channel];
    while (true)
    {
        system_disable_irq();
        int  k    = usb_buf->OutHead;
        bool done = true;
        if (usb_buf->out[k].state != OUT_Pending)
        {
            k = 1 - k; // the head buffer is not pending --> the other one may be
            if (usb_buf->out[k].state == OUT_Pending)
                usb_buf->OutHead = k;
        }

        if (usb_buf->out[k].state == OUT_Pending)
        {
            if (!buf_out_step(ep_channel, usb_buf, k))
            {
                system_enable_irq();
                return false; // Tx ring is full
            }

            if (usb_buf->out[k].remain == 0)
            {
                usb_buf->out[k].state = OUT_Free; // all frames of this buffer are stored
                usb_buf->OutHead = 1 - k;         // continue with the other buffer
            }
            done = false; // loop again
        }
        system_enable_irq();

        if (done)
            return true;
    }
}

// public function
// Discard the pending frames in the USB receive buffers of this endpoint (channel closed).
// Called from the USB interrupt (can_open() / can_close()) or with interrupts enabled from the main loop.
void buf_out_discard(uint8_t ep_channel)
{
    buf_class* usb_buf = &buf_inst[ep_channel];
    system_disable_irq();
    for (int k=0; k<2; k++)
    {
        if (usb_buf->out[k].state == OUT_Pending)
            usb_buf->out[k].state = OUT_Free;
    }
    system_enable_irq();
    // USBD_ResumeOutTransfer() arms a free buffer and accepts data from the host again
}

// private function
// Enqueue a Tx frame (kTxFrameElmue or kHostFrameLegacy) received from USB
// Called with interrupts disabled. The frame may be stored again later if STORE_Full is returned.
eStore buf_store_can_frame(uint8_t channel, uint8_t* can_frame)
{
    uint32_t can_id;
    uint8_t  flags;
    uint8_t  can_dlc = 0;
    uint8_t  marker  = 0;
    uint8_t* frame_data;
    bool     can_id_rtr;
    if (GLB_ProtoElmue) // new ElmüSoft protocol
    {
        kTxFrameElmue *tx_frame = (kTxFrameElmue*)can_frame;
        if (tx_frame->header.msg_type != MSG_TxFrame)
        {
            error_assert(channel, APP_CanTxFail, true); // both LED ON
            return STORE_Invalid; // host has sent an invalid frame
        }

        can_id     = tx_frame->can_id;
        flags      = tx_frame->flags;
        marker     = tx_frame->marker;
        frame_data = tx_frame->data_start;

        int byte_count = (int)tx_frame->header.size - (int)sizeof(kTxFrameElmue);
        if (byte_count < 0 || byte_count > 64)
        {
            error_assert(channel, APP_CanTxFail, true); // both LED ON
            return STORE_Invalid; // host has sent an invalid frame size
        }

        // Remote frames never send data bytes. The host can write the DLC value into the first data byte, otherwise DLC = 0 is sent.
        if (can_id & CAN_ID_RTR)
        {
            if (byte_count > 0)
                can_dlc = MIN(frame_data[0], 8);
        }
        else can_dlc = utils_byte_count_to_dlc(byte_count);
    }
    else // legacy Geschwister Schneider protocol
    {
        kHostFrameLegacy* tx_frame = (kHostFrameLegacy*)can_frame;

        // Although the multi channel firmware creates one USB interface for each CAN channel,
        // The legacy protocol routes all traffic of all CAN channels through the first USB interface (EP 81 / 02) for backward compatibility.
        // kHostFrameLegacy.channel tells the host which channel is the origin/destination of the packet.
        if (tx_frame->channel >= CHANNEL_COUNT)
        {
            // report on the first channel, the invalid channel must not be used as array index
            error_assert(0, APP_CanTxFail, true); // both LED ON
            return STORE_Invalid; // host has sent an invalid channel
        }
        channel = tx_frame->channel;

        can_id     = tx_frame->can_id;
        marker     = tx_frame->echo_id;
        flags      = tx_frame->flags;
        frame_data = tx_frame->pack_FD.data;
        can_dlc    = tx_frame->can_dlc;

        // The DLC is a 4 bit value. A larger value makes the HAL read past its DLC table and write past the Tx element in the message RAM.
        if (can_dlc > 15)
        {
            error_assert(channel, APP_CanTxFail, true); // both LED ON
            return STORE_Invalid; // host has sent an invalid DLC (no echo: the header cannot be sent back as a valid packet)
        }
    }

    // ------------------------------

    can_id_rtr = (can_id & CAN_ID_RTR) != 0;
    uint8_t rec_flags = 0;
    if (can_id & CAN_ID_29Bit)
    {
         rec_flags |= TXR_Extended;
         can_id &= CAN_MASK_29;
    }
    else can_id &= CAN_MASK_11;

    if (can_id_rtr)
        rec_flags |= TXR_Remote;

    if (can_dlc > 8)
        flags |= FRM_FDF;

    if (flags & FRM_FDF) // FDF bit is set if recessive
    {
        if (!can_using_FD(channel))
        {
            // the host tries to send a CAN FD packet in classic mode (data baudrate has not been set)
            error_assert(channel, APP_CanTxFail, true); // both LED ON

            // Legacy: free the host's Tx slot (see buf_clear_fifos()). Sent as classic echo with max 8 bytes.
            if (!GLB_ProtoElmue)
            {
                FDCAN_TxHeaderTypeDef tx_header = {0};
                tx_header.Identifier    = can_id;
                tx_header.IdType        = (rec_flags & TXR_Extended) ? FDCAN_EXTENDED_ID  : FDCAN_STANDARD_ID;
                tx_header.TxFrameType   = (rec_flags & TXR_Remote)   ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
                tx_header.FDFormat      = FDCAN_CLASSIC_CAN;
                tx_header.BitRateSwitch = FDCAN_BRS_OFF;
                tx_header.DataLength    = MIN(can_dlc, 8);
                tx_header.MessageMarker = marker;
                buf_send_fake_echo(channel, &tx_header, frame_data);
            }
            return STORE_Invalid;
        }

        rec_flags |= TXR_FD;

        // This was totally wrong in the orginal code (fixed by Elmüsoft)
        if (flags & FRM_BRS) // BRS bit is set if recessive
            rec_flags |= TXR_BRS;
    }

    // Remote frames never send data bytes --> nothing is stored
    if (!txr_write(&buf_inst[channel].tx_ring, can_id, rec_flags, can_dlc, marker, frame_data))
        return STORE_Full;

    return STORE_OK;
}

// Enqueue a packet for CAN bus (CAN bridge, main loop).
bool buf_store_tx_packet(uint8_t channel, FDCAN_TxHeaderTypeDef* tx_header, uint8_t* tx_data)
{
    uint8_t flags = 0;
    if (tx_header->IdType        == FDCAN_EXTENDED_ID)  flags |= TXR_Extended;
    if (tx_header->TxFrameType   == FDCAN_REMOTE_FRAME) flags |= TXR_Remote;
    if (tx_header->FDFormat      == FDCAN_FD_CAN)       flags |= TXR_FD;
    if (tx_header->BitRateSwitch == FDCAN_BRS_ON)       flags |= TXR_BRS;

    if (txr_write(&buf_inst[channel].tx_ring, tx_header->Identifier, flags, tx_header->DataLength, tx_header->MessageMarker, tx_data))
        return true;

    // in case of buffer overflow inform the host immediately, so the host stops sending more packets and displays an error to the user.
    error_assert(channel, APP_CanTxOverflow, true); // Both LED's = ON
    return false;
}

// ---------------------------------------------------------------------------------------------------

// Convert FDCAN header bits into the ID + flags that are sent to the host
static inline uint32_t rx_make_id(bool extended, bool remote, uint32_t identifier)
{
    uint32_t can_id;
    if (extended) can_id = (identifier & CAN_MASK_29) | CAN_ID_29Bit;
    else          can_id = (identifier & CAN_MASK_11);

    if (remote)
        can_id |= CAN_ID_RTR;
    return can_id;
}

static inline uint8_t rx_make_flags(bool fd_format, bool brs, bool esi_passive)
{
    uint8_t flags = 0;
    if (fd_format)
    {
        flags |= FRM_FDF;
        if (brs)         flags |= FRM_BRS;
        if (esi_passive) flags |= FRM_ESI;
    }
    return flags;
}

// public function
// Enqueue a CAN Rx packet for the host (HAL path, used for bridge mode and for fake echoes).
// rx_data is a 64 byte buffer with the received / sent data bytes
void buf_store_rx_packet(uint8_t channel, FDCAN_RxHeaderTypeDef *rx_header, uint8_t *rx_data)
{
    buf_store_rx_packet_echo(channel, rx_header, rx_data, ECHO_RxData);
}
// private function
// fake_echo is only used for legacy mode
void buf_store_rx_packet_echo(uint8_t channel, FDCAN_RxHeaderTypeDef *rx_header, uint8_t *rx_data, uint32_t fake_echo)
{
    uint32_t can_id = rx_make_id(rx_header->IdType == FDCAN_EXTENDED_ID, rx_header->RxFrameType == FDCAN_REMOTE_FRAME, rx_header->Identifier);
    uint8_t  flags  = rx_make_flags(rx_header->FDFormat           == FDCAN_FD_CAN,
                                    rx_header->BitRateSwitch      == FDCAN_BRS_ON,
                                    rx_header->ErrorStateIndicator == FDCAN_ESI_PASSIVE);

    // ring overflow is reported in buf_process()
    buf_put_rx(channel, can_id, flags, rx_header->DataLength, rx_header->RxTimestamp, rx_data, fake_echo);
}

// private function
// Write a received CAN frame as minimized message directly into the ring buffer.
// data points to the data bytes (message RAM or buffer). dlc is the DLC code 0...15.
// Returns false if the ring is full (the frame is dropped and ring.full is set).
bool buf_put_rx(uint8_t channel, uint32_t can_id, uint8_t flags, uint8_t dlc, uint32_t timestamp, const volatile uint8_t* data, uint32_t echo_id)
{
    buf_class* usb_buf = buf_get_inst_for_usb(channel);
    kRingToken tok;

    if (GLB_ProtoElmue) // new Elm\xfcSoft protocol
    {
        // Only the data bytes that are in use are stored. If a CAN frame has only 2 data bytes, send only 2 data bytes over USB.
        // For remote frames the DLC from the Rx packet is transmitted in the first data byte to the host.
        bool     remote = (can_id & CAN_ID_RTR) != 0;
        bool     stamp  = (GLB_UserFlags[channel] & USR_Timestamp) != 0;
        uint32_t count  = remote ? 1 : (uint32_t)utils_dlc_to_byte_count(dlc);
        uint32_t size   = sizeof(kRxFrameElmue) + count - (stamp ? 0 : 4); // sizeof(kRxFrameElmue) includes the timestamp

        uint8_t* p = ring_reserve(&usb_buf->ring, size, &tok);
        if (!p)
            return false;

        // kRxFrameElmue is a packed struct --> no unaligned access problems on Cortex-M0+
        kRxFrameElmue* frame   = (kRxFrameElmue*)p;
        frame->header.size     = size;
        frame->header.msg_type = MSG_RxFrame;
        frame->flags           = flags;
        frame->can_id          = can_id;

        uint8_t* dest = p + offsetof(kRxFrameElmue, data_no_stamp);
        if (stamp)
        {
            frame->timestamp = timestamp; // 32 bit (extended in system_extend_timestamp())
            dest += sizeof(uint32_t);
        }

        if (remote) dest[0] = dlc;
        else        for (uint32_t i=0; i<count; i++) dest[i] = data[i]; // byte access: the source may be the FDCAN message RAM

        ring_commit(&usb_buf->ring, &tok);
        return true;
    }
    else // legacy Geschwister Schneider protocol
    {
        // Build the frame on the stack: kHostFrameLegacy is 4 byte aligned, the ring position is not.
        kHostFrameLegacy frame;
        bool fd = (flags & FRM_FDF) != 0;
        memset(&frame, 0, sizeof(frame));
        frame.channel = channel;
        frame.flags   = flags;
        frame.can_id  = can_id;
        frame.can_dlc = dlc;
        frame.echo_id = echo_id;

        // For CAN FD up to 64 bytes, for classic CAN max 8 bytes (a classic DLC > 8 means 8 bytes)
        uint32_t count = utils_dlc_to_byte_count(dlc);
        if (count > (fd ? 64u : 8u)) count = fd ? 64 : 8;
        if ((can_id & CAN_ID_RTR) == 0)
            for (uint32_t i=0; i<count; i++) frame.raw_data[i] = data[i];

        // In the inefficient legacy GS protocol the timestamp comes behind the data bytes
        if (fd) frame.pack_FD.timestamp_us      = timestamp;
        else    frame.pack_classic.timestamp_us = timestamp;

        // The frame occupies a fix size in the ring, one frame per USB transfer: 80 bytes for FD, 24 bytes for classic
        return buf_put_copy(usb_buf, &frame, fd ? sizeof(kHostFrameLegacy) : 24);
    }
}

// Direct path (Candlelight only): called from can_process() instead of HAL_FDCAN_GetRxMessage() + buf_store_rx_packet().
// Reads the oldest element of Rx FIFO 0 directly from the FDCAN message RAM, writes the minimized message into the ring buffer
// and acknowledges the FIFO element. Returns false if the FIFO is empty.
// rx_header is filled with the header only (no data bytes, no filter info) for the bus load calculation. rx_header->RxTimestamp is the extended 32 bit value.
// This code does the same as HAL_FDCAN_GetRxMessage() for STM32G4 and STM32G0 (same register layout and Rx element layout).
// ATTENTION: Must be called from the main loop only (not from an interrupt).
// Rx element (18 words = 72 bytes):  R0: ESI[31] XTD[30] RTR[29] ID[28:0] (11 bit ID in [28:18])
//                                    R1: ANMF[31] FIDX[30:24] FDF[21] BRS[20] DLC[19:16] RXTS[15:0]
//                                    R2...R17: data bytes
bool buf_rx_fifo0_direct(uint8_t channel, FDCAN_HandleTypeDef* hfdcan, FDCAN_RxHeaderTypeDef* rx_header)
{
    FDCAN_GlobalTypeDef* can = hfdcan->Instance;

    uint32_t rxf0s = can->RXF0S;
    if ((rxf0s & FDCAN_RXF0S_F0FL) == 0U)
        return false; // Rx FIFO 0 is empty

    // Get index: oldest element. In overwrite mode with a full FIFO the oldest element has been overwritten --> next one
    // (the firmware uses blocking mode, but this is the same behavior as in the HAL)
    uint32_t get_idx = (rxf0s & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
    if ((rxf0s & FDCAN_RXF0S_F0F) != 0U && (can->RXGFC & FDCAN_RXGFC_F0OM) != 0U)
    {
        get_idx ++;
        if (get_idx >= RX_FIFO0_ELEMENTS)
            get_idx -= RX_FIFO0_ELEMENTS;
    }

    // Rx FIFO 0 element address in the message RAM
    const volatile uint32_t* element = (const volatile uint32_t*)(hfdcan->msgRam.RxFIFO0SA + get_idx * RX_ELEMENT_SIZE);
    uint32_t r0 = element[0];
    uint32_t r1 = element[1];

    bool     extended = (r0 & 0x40000000U) != 0;
    bool     remote   = (r0 & 0x20000000U) != 0;
    bool     esi      = (r0 & 0x80000000U) != 0;
    bool     fd       = (r1 & 0x00200000U) != 0;
    bool     brs      = (r1 & 0x00100000U) != 0;
    uint32_t id       = extended ? (r0 & 0x1FFFFFFFU) : ((r0 & 0x1FFC0000U) >> 18);
    uint32_t dlc      = (r1 & 0x000F0000U) >> 16;

    // convert 16 bit timestamp --> 32 bit
    uint32_t timestamp = system_extend_timestamp(r1 & 0xFFFFU);

    // header for can_process() (same values as HAL_FDCAN_GetRxMessage() returns)
    rx_header->Identifier          = id;
    rx_header->IdType              = r0 & 0x40000000U; // FDCAN_EXTENDED_ID  / FDCAN_STANDARD_ID
    rx_header->RxFrameType         = r0 & 0x20000000U; // FDCAN_REMOTE_FRAME / FDCAN_DATA_FRAME
    rx_header->ErrorStateIndicator = r0 & 0x80000000U; // FDCAN_ESI_PASSIVE  / FDCAN_ESI_ACTIVE
    rx_header->RxTimestamp         = timestamp;
    rx_header->DataLength          = dlc;
    rx_header->BitRateSwitch       = r1 & 0x00100000U; // FDCAN_BRS_ON / FDCAN_BRS_OFF
    rx_header->FDFormat            = r1 & 0x00200000U; // FDCAN_FD_CAN / FDCAN_CLASSIC_CAN
    rx_header->FilterIndex         = (r1 & 0x7F000000U) >> 24;
    rx_header->IsFilterMatchingFrame = (r1 & 0x80000000U) >> 31;

    // If the ring is full the frame is dropped (ring.full is reported in buf_process()), but the FIFO element is always acknowledged.
    buf_put_rx(channel, rx_make_id(extended, remote, id), rx_make_flags(fd, brs, esi), dlc, timestamp,
               (const volatile uint8_t*)(element + 2), ECHO_RxData);

    // Acknowledge: the FIFO element has been read and can be overwritten by the next received frame
    can->RXF0A = get_idx;
    return true;
}

// a CAN packet from the Tx FIFO has been sent and acknowledged on CAN bus --> send marker to host.
// the legacy protocol never comes here. It sends a fake echo.
void buf_store_tx_echo(uint8_t channel, FDCAN_TxEventFifoTypeDef* tx_event)
{
    if (!GLB_ProtoElmue) // legacy protocol -> Tx Echo not supported
        return;

    bool stamp = (GLB_UserFlags[channel] & USR_Timestamp) != 0;
    uint32_t size = sizeof(kTxEchoElmue) - (stamp ? 0 : 4);

    buf_class* usb_buf = buf_get_inst_for_usb(channel);
    kRingToken tok;
    uint8_t* p = ring_reserve(&usb_buf->ring, size, &tok); // overflow is reported in buf_process()
    if (!p)
        return;

    kTxEchoElmue* echo = (kTxEchoElmue*)p;
    echo->header.size     = size;
    echo->header.msg_type = MSG_TxEcho;
    echo->marker          = tx_event->MessageMarker;
    if (stamp)
        echo->timestamp   = tx_event->TxTimestamp; // 32 bit (extended in can_process())

    ring_commit(&usb_buf->ring, &tok);
}

// append an error frame to the host_buffer
void buf_store_error(uint8_t channel)
{
    uint32_t u32_Timestamp = system_get_timestamp();
    
    kHostFrameUnion k_HostFrame; // size = 80 byte
    memset(&k_HostFrame, 0, sizeof(k_HostFrame));    

    kHostFrameLegacy* frame_gs    = &k_HostFrame.Legacy;
    kErrorElmue*      frame_elmue = &k_HostFrame.Error;

    uint8_t* frame_data;
    if (GLB_ProtoElmue) // new ElmüSoft protocol
        frame_data = frame_elmue->err_data;
    else // legacy Geschwister Schneider protocol
        frame_data = frame_gs->pack_classic.data;

    uint32_t can_id = 0;

    // get errors that are still present after the last error_clear()
    kCanErrorState* state = error_get_state(channel);
    switch (state->bus_status)
    {
        case BUS_StatusOff:
            can_id |= ERID_Bus_is_off;
            break;
        case BUS_StatusPassive:
            if (state->tx_err_count > 0) frame_data[1] |= ER1_Tx_Passive_status_reached;
            if (state->rx_err_count > 0) frame_data[1] |= ER1_Rx_Passive_status_reached;
            break;
        case BUS_StatusWarning: // status Warning may be reported although there are only 60 errors (normally > 96) !!!
            if (state->tx_err_count > 0) frame_data[1] |= ER1_Tx_Errors_at_warning_level;
            if (state->rx_err_count > 0) frame_data[1] |= ER1_Rx_Errors_at_warning_level;
            break;
        default:
            if (state->back_to_active) // the bus has returned from a previous Warning, Passive or Off state to Active
                frame_data[1] |= ER1_Bus_is_back_active;
            break;
    }

    switch (state->last_proto_err)
    {
        case FDCAN_PROTOCOL_ERROR_ACK:
            can_id |= ERID_No_ACK_received;
            break;
        case FDCAN_PROTOCOL_ERROR_CRC:
            can_id |= ERID_CRC_Error;
            break;
        case FDCAN_PROTOCOL_ERROR_STUFF:
            frame_data[2] |= ER2_Bit_stuffing_error;
            break;
        case FDCAN_PROTOCOL_ERROR_FORM:
            frame_data[2] |= ER2_Frame_format_error;
            break;
        case FDCAN_PROTOCOL_ERROR_BIT1:
            frame_data[2] |= ER2_Unable_to_send_recessive_bit;
            break;
        case FDCAN_PROTOCOL_ERROR_BIT0:
            frame_data[2] |= ER2_Unable_to_send_dominant_bit;
            break;
    }

    if (!GLB_ProtoElmue) // legacy mode
    {
        // The host uses the new protocol    --> all the app_flags are sent in byte 5
        // The host uses the legacy protocol --> clone the flags to ID and Byte 1
        // APP_CanRxFail and APP_CanTxFail cannot be sent as there is no legacy error flag available.
        if (state->app_flags & APP_CanTxTimeout)  can_id        |= ERID_Tx_Timeout;
        if (state->app_flags & APP_UsbInOverflow) frame_data[1] |= ER1_Rx_Buffer_Overflow;
        if (state->app_flags & APP_CanTxOverflow) frame_data[1] |= ER1_Tx_Buffer_Overflow;

        // These flags are useless, the information is already in the bytes 1 and 2,
        // but for compatibility with legacy software they are also set.
        if (frame_data[1] > 0) can_id |= ERID_Controller_problem;
        if (frame_data[2] > 0) can_id |= ERID_Protocol_violation;
    }

    // Byte 5 was unused in legacy firmware. The new firmware transmits more error details here.
    // The legacy firmware only supported ER1_Rx/Tx_Buffer_Overflow. The app_flags give more details.
    frame_data[5] = state->app_flags;
	frame_data[6] = state->tx_err_count;
	frame_data[7] = state->rx_err_count;

    if (GLB_ProtoElmue) // new ElmüSoft protocol
    {
        frame_elmue->header.size     = sizeof(kErrorElmue);
        frame_elmue->header.msg_type = MSG_Error;
        frame_elmue->err_id          = can_id; // the flag CAN_ID_Error is not needed as we have MSG_Error
        frame_elmue->timestamp       = u32_Timestamp;

        if ((GLB_UserFlags[channel] & USR_Timestamp) == 0)
            frame_elmue->header.size -= 4;
    }
    else // legacy Geschwister Schneider protocol
    {
        frame_gs->channel = channel;
        frame_gs->echo_id = ECHO_RxData;
        frame_gs->can_id  = can_id | CAN_ID_Error;
        frame_gs->can_dlc = 8;
        frame_gs->pack_classic.timestamp_us = u32_Timestamp;
    }
    
    // Elmue: exact message size (without timestamp 4 bytes less), legacy: classic frame (24 bytes)
    uint32_t msg_size = GLB_ProtoElmue ? frame_elmue->header.size : 24;
    buf_put_copy(buf_get_inst_for_usb(channel), &k_HostFrame, msg_size); // overflow is reported in buf_process()

    error_clear(channel);
}

// Send a debug message or busload report to the host (Elmue messages: kStringElmue, kBusloadElmue)
// May be called from the main loop and from USB interrupts (control requests).
bool buf_store_host_packet(uint8_t channel, void* packet, int size)
{
    if (!GLB_ProtoElmue || size < (int)sizeof(kHeader) || size > 255)
        return false; // these messages do not exist in the legacy protocol

    return buf_put_copy(buf_get_inst_for_usb(channel), packet, size); // overflow is reported in buf_process()
}

// ---------------------------------------------

buf_class* buf_get_instance(uint8_t channel)
{
    return &buf_inst[channel];
}

// Although the multi channel firmware creates one USB interface for each CAN channel,
// The legacy protocol routes all traffic of all CAN channels through the first USB interface (EP 81 / 02) for backward compatibility.
// kHostFrameLegacy.channel tells the host which channel is the origin/destination of the packet.
buf_class* buf_get_inst_for_usb(uint8_t channel)
{
    if (GLB_ProtoElmue)
        return &buf_inst[channel]; // ElmüSoft -> send each CAN channel through it's own USB interface 0, 2 or 3
    else
        return &buf_inst[0];       // Legacy   -> send all CAN channels through USB interface 0
}

// ============================================ RING ===================================================
// Byte ring buffer for USB IN data. See buffer.h for the description of the pointers.
//
// Writers (several contexts!):
//   main loop      : can_process() (Rx frames, Tx echoes, errors, debug messages), buf_process_can() (legacy fake echo)
//   USB OUT IRQ    : buf_store_can_frame() -> buf_send_fake_echo()/buf_store_rx_packet_echo()  (legacy only)
//   USB control IRQ: control_send_debug_mesg() -> buf_store_host_packet(), can_open()/can_close() -> buf_clear_fifos()
// Reader: buf_process_host() in the main loop, release in USB_IRQ_DataIn().
// ring_reserve() / ring_commit() / ring_take() / ring_release() change the pointers with interrupts disabled for a few cycles.
// The message bytes are written between reserve and commit with interrupts enabled.
// A USB IRQ may interrupt a main loop writer between reserve and commit and write its own message behind the reserved region.
// This message is committed out of order: cm stays in front of the uncommitted region of the main loop and blocks the reader there.
// When the main loop commits its region, cm jumps over both. Interrupts never nest writers deeper than 2 levels.

static inline uint32_t ring_lock()
{
    uint32_t primask = __get_PRIMASK(); // restore the previous state: may be called from an interrupt
    __disable_irq();
    return primask;
}
static inline void ring_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

// discard all data, including a transfer that is in progress (USBD_AbortInTransfer() must have been called before)
void ring_reset(kRing* r)
{
    uint32_t pm = ring_lock();
    r->wr = r->cm = r->snd = r->rel = r->inf_end = RING_BASE;
    r->end_mark = r->done_s = r->done_e = 0;
    r->wrapped = r->inflight = r->done_valid = r->full = false;
    r->epoch ++; // reservations of interrupted writers are invalidated
    ring_unlock(pm);
}

// (interrupts disabled) set the commit pointer and skip the wrap gap and regions that have been committed out of order
static void ring_set_cm(kRing* r, uint32_t cm)
{
    while (true)
    {
        if (r->wrapped && cm == r->end_mark)
            cm = RING_BASE;

        if (r->done_valid && r->done_s == cm)
        {
            cm = r->done_e;
            r->done_valid = false;
            continue;
        }
        break;
    }
    r->cm = cm;
}

// Reserve size contiguous bytes. Returns NULL if there is no space (ring.full is set).
// The caller must write the message and call ring_commit() with the token. Until then the reader is blocked at this position.
uint8_t* ring_reserve(kRing* r, uint32_t size, kRingToken* tok)
{
    uint8_t* ptr = NULL;
    uint32_t pm  = ring_lock();

    uint32_t pos = 0;
    bool     ok  = false;
    if (!r->wrapped)
    {
        if (r->wr + size <= RING_SIZE) // fits in the tail
        {
            pos = r->wr;
            ok  = true;
        }
        else if (r->rel == r->wr) // The ring is completely empty --> restart at the beginning (no gap)
        {
            r->wr = r->cm = r->snd = r->rel = r->inf_end = RING_BASE;
            pos = RING_BASE;
            ok  = true;
        }
        else if (RING_BASE + size + RING_GUARD <= r->rel) // wrap around: a message is never split
        {
            r->end_mark = r->wr; // the tail ends here
            r->wrapped  = true;
            pos = RING_BASE;
            ok  = true;

            // reader pointers that already have reached the end of the tail continue at the beginning
            if (r->cm  == r->end_mark) r->cm  = RING_BASE;
            if (r->snd == r->end_mark) r->snd = RING_BASE;
        }
    }
    else if (r->wr + size + RING_GUARD <= r->rel) // wrapped: free space between wr and rel (RING_GUARD bytes are kept free for the blob header)
    {
        pos = r->wr;
        ok  = true;
    }

    if (ok)
    {
        r->wr      = pos + size;
        tok->start = pos;
        tok->end   = pos + size;
        tok->epoch = r->epoch;
        ptr = &r->data[pos];
    }
    else r->full = true; // Overflow: the message is dropped. Reported in buf_process() with APP_UsbInOverflow.

    ring_unlock(pm);
    return ptr;
}

// The message is complete and can be sent.
void ring_commit(kRing* r, const kRingToken* tok)
{
    uint32_t pm = ring_lock();
    if (tok->epoch == r->epoch) // else: the ring has been reset meanwhile --> the message is discarded
    {
        if (tok->start == r->cm)
        {
            ring_set_cm(r, tok->end);
        }
        else // an older reservation (interrupted writer) is still not committed --> remember this region
        {
            if      (r->done_valid && r->done_s == tok->end)   r->done_s = tok->start;
            else if (r->done_valid && r->done_e == tok->start) r->done_e = tok->end;
            else
            {
                r->done_s = tok->start;
                r->done_e = tok->end;
                r->done_valid = true;
            }
        }
    }
    ring_unlock(pm);
}

// Reserve + copy + commit
bool buf_put_copy(buf_class* usb_buf, const void* msg, uint32_t size)
{
    kRingToken tok;
    uint8_t* p = ring_reserve(&usb_buf->ring, size, &tok);
    if (!p)
        return false;

    memcpy(p, msg, size);
    ring_commit(&usb_buf->ring, &tok);
    return true;
}

// Reader: select the next transfer, only committed data is used. Returns the length (0 = nothing to send) and a pointer into the ring.
// The selected region stays reserved (inflight) until ring_release() is called when the USB transfer has been completed.
// Blob mode: the 2 byte kBlob header is written in place into the 2 bytes in front of the first message (they are already sent / scratch bytes
// that the writer cannot use, because rel is moved in front of them and RING_GUARD keeps them free).
uint32_t ring_take(kRing* r, eRingMode mode, uint8_t** out)
{
    uint32_t pm = ring_lock();
    if (r->inflight || r->snd == r->cm)
    {
        ring_unlock(pm);
        return 0;
    }

    uint32_t start = r->snd;
    // if the writer has wrapped and the reader is still in the tail: only the data until the end of the tail is contiguous
    uint32_t cend  = (r->wrapped && r->cm < r->snd) ? r->end_mark : r->cm;
    uint32_t epoch = r->epoch;
    ring_unlock(pm);

    // Walk through the messages with interrupts enabled. Committed bytes are never modified by writers.
    // If an interrupt resets the ring meanwhile, the epoch has changed and the result is discarded.
    uint32_t len = 0, count = 0, pos = start;
    if (mode == RING_Legacy)
    {
        if (start + 12 <= cend)
        {
            len   = (r->data[start + 10] & FRM_FDF) ? sizeof(kHostFrameLegacy) : 24; // flags
            count = 1;
            if (start + len > cend) len = count = 0;
        }
    }
    else
    {
        while (pos < cend)
        {
            uint32_t size = r->data[pos]; // kHeader.size
            if (size < sizeof(kHeader) || pos + size > cend)
                break; // corrupt (never happens)

            if (count > 0)
            {
                if (mode == RING_Single)
                    break;
                if (mode == RING_Blob && (count >= 250 || sizeof(kBlob) + len + size >= MAX_BLOB_SIZE))
                    break;
                if (mode == RING_Stream && len + size > MAX_BLOB_SIZE)
                    break;
            }
            len   += size;
            pos   += size;
            count ++;
        }
    }

    pm = ring_lock();
    if (r->epoch != epoch || r->inflight)
    {
        ring_unlock(pm);
        return 0;
    }

    if (count == 0) // corrupt data: discard everything (this never happens)
    {
        ring_unlock(pm);
        ring_reset(r);
        return 0;
    }

    bool     blob = (mode == RING_Blob && count > 1); // a single message is sent without blob header as before
    uint32_t sent = start;                            // first byte that is sent
    if (blob)
    {
        sent  = start - sizeof(kBlob);
        r->rel = sent; // protect the header bytes against writers
    }

    r->inflight = true;
    r->inf_end  = start + len;
    r->snd      = start + len;
    if (r->wrapped && r->snd == r->end_mark)
        r->snd = RING_BASE;
    ring_unlock(pm);

    if (blob)
    {
        r->data[sent]     = count;       // kBlob.frame_count
        r->data[sent + 1] = MSG_RxBlob;  // kBlob.msg_type
        len += sizeof(kBlob);
    }

    *out = &r->data[sent];
    return len;
}

// The USB transfer that has been started by ring_take() has been completed -> the bytes are free again
static void ring_release(kRing* r)
{
    uint32_t pm = ring_lock();
    if (r->inflight)
    {
        r->inflight = false;
        r->full     = false;
        r->rel      = r->inf_end;
        if (r->wrapped && r->rel == r->end_mark) // the tail has been sent completely
        {
            r->rel     = RING_BASE;
            r->inf_end = RING_BASE;
            r->wrapped = false;
        }
    }
    ring_unlock(pm);
}

// public, called from USB_IRQ_DataIn()
void buf_release_inflight(buf_class* usb_buf)
{
    ring_release(&usb_buf->ring);
}

// public, called from USB_IRQ_DataIn(): is committed data waiting to be sent?
bool buf_has_pending(buf_class* usb_buf)
{
    return usb_buf->ring.cm != usb_buf->ring.snd;
}

// ============================================ TX RING ================================================
// Variable length records for Tx frames, see buffer.h.
// Writers: USB OUT interrupt (and main loop for pending frames), main loop (CAN bridge). Reader: main loop (buf_process_can()).
// A record is written completely with interrupts disabled (max 72 bytes). The reader uses the record in place:
// it is only released by txr_pop() after it has been copied into the FDCAN message RAM.

void txr_reset(kTxRing* t)
{
    system_disable_irq();
    t->rd    = 0;
    t->wr    = 0;
    t->used  = 0;
    t->count = 0;
    t->epoch ++;
    system_enable_irq();
}

// Store a frame. data must contain the data bytes of the DLC (nothing is read for remote frames).
// returns false if the ring is full
bool txr_write(kTxRing* t, uint32_t id, uint8_t flags, uint8_t dlc, uint8_t marker, const uint8_t* data)
{
    uint32_t count = (flags & TXR_Remote) ? 0 : (uint32_t)utils_dlc_to_byte_count(dlc & 0x0F);
    uint32_t size  = sizeof(kTxRecord) + ((count + 3) & ~3u);

    uint32_t primask = __get_PRIMASK(); // may be called with interrupts already disabled
    __disable_irq();

    uint32_t wr  = t->wr;
    uint32_t pad = (wr + size > TX_RING_SIZE) ? TX_RING_SIZE - wr : 0; // unused tail in front of a wrap
    if (t->used + pad + size > TX_RING_SIZE)
    {
        __set_PRIMASK(primask);
        return false;
    }

    uint8_t* base = (uint8_t*)t->data;
    if (pad)
    {
        ((kTxRecord*)(base + wr))->id = TXR_WRAP_ID; // pad is at least 4 bytes (wr is always < TX_RING_SIZE)
        wr = 0;
    }

    kTxRecord* rec = (kTxRecord*)(base + wr);
    rec->id     = id;
    rec->flags  = flags;
    rec->dlc    = dlc & 0x0F;
    rec->marker = marker;
    rec->size   = (uint8_t)size;
    if (count)
    {
        // The last word is padded with zeros. The source may be unaligned.
        ((uint32_t*)(rec + 1))[(count - 1) / 4] = 0;
        memcpy(rec + 1, data, count);
    }

    wr += size;
    if (wr >= TX_RING_SIZE) wr = 0;
    t->wr     = wr;
    t->used  += pad + size;
    t->count ++;

    __set_PRIMASK(primask);
    return true;
}

// Get the oldest record without removing it. Main loop only. Returns NULL if empty.
kTxRecord* txr_peek(kTxRing* t)
{
    if (t->count == 0)
        return NULL;

    system_disable_irq();
    uint32_t   rd  = t->rd;
    kTxRecord* rec = (kTxRecord*)((uint8_t*)t->data + rd);
    if (rec->id == TXR_WRAP_ID) // skip the unused tail
    {
        t->used -= TX_RING_SIZE - rd;
        t->rd    = 0;
        rec = (kTxRecord*)t->data;
    }
    system_enable_irq();
    return rec;
}

// Remove the record that txr_peek() has returned. Main loop only.
// epoch must be read before txr_peek(): if the ring has been reset meanwhile (channel closed in the USB interrupt)
// the record does not exist anymore and a new record at the same position must not be removed.
void txr_pop(kTxRing* t, uint32_t epoch)
{
    system_disable_irq();
    if (t->count > 0 && t->epoch == epoch)
    {
        kTxRecord* rec = (kTxRecord*)((uint8_t*)t->data + t->rd);
        uint32_t   rd  = t->rd + rec->size;
        t->rd    = (rd >= TX_RING_SIZE) ? 0 : rd;
        t->used -= rec->size;
        t->count --;

        // Empty: start again at offset 0, so the largest possible contiguous space is available.
        if (t->count == 0)
        {
            t->rd   = 0;
            t->wr   = 0;
            t->used = 0;
        }
    }
    system_enable_irq();
}

// Build the HAL Tx header for a record.
void txr_make_header(uint8_t channel, const kTxRecord* rec, FDCAN_TxHeaderTypeDef* tx_header)
{
    tx_header->Identifier          = rec->id;
    tx_header->IdType              = (rec->flags & TXR_Extended) ? FDCAN_EXTENDED_ID  : FDCAN_STANDARD_ID;
    tx_header->TxFrameType         = (rec->flags & TXR_Remote)   ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    tx_header->FDFormat            = (rec->flags & TXR_FD)       ? FDCAN_FD_CAN       : FDCAN_CLASSIC_CAN;
    tx_header->BitRateSwitch       = (rec->flags & TXR_BRS)      ? FDCAN_BRS_ON       : FDCAN_BRS_OFF;
    tx_header->DataLength          = rec->dlc;
    tx_header->ErrorStateIndicator = can_is_passive(channel) ? FDCAN_ESI_PASSIVE : FDCAN_ESI_ACTIVE;
    tx_header->TxEventFifoControl  = FDCAN_STORE_TX_EVENTS; // always! Tx Event flashes the Tx LED
    tx_header->MessageMarker       = rec->marker;
}
