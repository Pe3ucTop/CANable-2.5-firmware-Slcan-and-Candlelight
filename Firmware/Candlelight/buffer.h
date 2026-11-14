/*
 * Copyright (c) 2010 Isilon Systems, Inc.
 * Copyright (c) 2010 iX Systems, Inc.
 * Copyright (c) 2010 Panasas, Inc.
 * Copyright (c) 2013-2016 Mellanox Technologies, Ltd.
 * All rights reserved.
 *
 * FreeBSD License
*/

#pragma once
#include "system.h"
#include "error.h"
#include "candlelight_def.h"
#include "usb_def.h"

// The Tx ring stores up to 3 Tx messages less than the host may send (the FDCAN Tx FIFO holds 3 more).
// If another adapter is opened and acknowledges them all we are flooded with Tx events to be sent to the host.
// So the host buffer should be large enough to avoid error APP_UsbInOverflow.
#define HOST_QUEUE_SIZE     70

// ---------------------------------------------------------------------------------------------
// Tx ring buffer (host --> CAN bus): replaces the old FIFO of 64 fix 100 byte elements (FDCAN_TxHeaderTypeDef + 64 data bytes).
// Each frame is stored as kTxRecord (8 bytes) + only the data bytes that are in use, rounded up to a multiple of 4.
// A classic frame with 8 data bytes needs 16 bytes, a CAN FD frame with 64 data bytes 72 bytes.
// The records are 4 byte aligned (Cortex-M0+ has no unaligned access).
// If a record does not fit into the tail of the buffer, the first word of the tail is set to TXR_WRAP_ID and the record starts at 0.
// The size is reported to the host in kBoardInfo.TxQueueBytes.
// ---------------------------------------------------------------------------------------------
#if defined(STM32G473xx) // 128 kB RAM
    #if CHANNEL_COUNT == 1
        #define TX_RING_SIZE    32768
    #elif CHANNEL_COUNT == 2
        #define TX_RING_SIZE    16384
    #else
        #define TX_RING_SIZE    12288
    #endif
#else // STM32G431: 32 kB RAM, STM32G0B1: linker script uses 36 kB
    #define TX_RING_SIZE        8192
#endif

#define TX_REC_MAX          (sizeof(kTxRecord) + 64) // the largest record
#define TXR_WRAP_ID         0xFFFFFFFF               // kTxRecord.id: the rest of the buffer is unused, continue at offset 0

typedef enum
{
    TXR_Extended = 0x01, // 29 bit ID
    TXR_Remote   = 0x02, // remote frame (no data bytes are stored)
    TXR_FD       = 0x04, // CAN FD frame
    TXR_BRS      = 0x08, // CAN FD bit rate switch
} eTxRecFlags;

typedef struct
{
    uint32_t id;       // 11 or 29 bit CAN ID or TXR_WRAP_ID
    uint8_t  flags;    // eTxRecFlags
    uint8_t  dlc;      // DLC code 0...15
    uint8_t  marker;   // Elmue: echo marker, legacy: echo_id
    uint8_t  size;     // size of the entire record in bytes (8...72), the data bytes follow
} __attribute__ ((aligned (4))) kTxRecord;

// Writers: USB OUT interrupt and main loop (CAN bridge), reader: main loop. All pointers are modified with interrupts disabled.
typedef struct
{
    uint32_t      data[TX_RING_SIZE / 4];
    __IO uint32_t rd;    // private: oldest record
    __IO uint32_t wr;    // private: next free byte, always < TX_RING_SIZE
    __IO uint32_t used;  // private: bytes in use, including the unused tail in front of a wrap
    __IO uint32_t count; // read only: count of records
    __IO uint32_t epoch; // private: incremented by txr_reset() (from the USB interrupt while the main loop sends a record)
} kTxRing;

// ---------------------------------------------------------------------------------------------
// USB OUT reception with 2 buffers:
// A blob from the host may contain more frames than the Tx ring can store at the moment.
// The frames that fit are stored, the rest stays in the receive buffer (pending) and the OUT endpoint NAKs the host.
// The main loop stores the pending frames when the Tx ring has space again and then accepts data from the host again.
// The OUT endpoint is double buffered: one more packet may already be in the PMA when NAK is set.
// Therefore reception continues into the second buffer, so the pending frames in the first buffer are not overwritten.
// ---------------------------------------------------------------------------------------------
typedef enum
{
    OUT_Free,     // not in use
    OUT_Armed,    // passed to the HAL to receive the next transfer
    OUT_Pending,  // received, contains frames that are not yet stored in the Tx ring
} eOutState;

typedef struct
{
    __IO uint8_t  state;   // eOutState
    __IO bool     started; // the blob header has been parsed (offset, remain are valid)
    __IO uint8_t  remain;  // count of frames that are not yet stored
    __IO uint16_t offset;  // offset of the next frame
    __IO uint16_t length;  // count of bytes received
} kOutBuf;

// ---------------------------------------------------------------------------------------------
// USB IN ring buffer (byte ring): replaces the old FIFO of 70 fix 80 byte elements.
// Each message is stored with its exact length (kHeader.size), the next message follows immediately without padding.
// Legacy GS frames have no length field and are stored with a fix length of 24 (classic) or 80 (CAN FD) bytes.
// The first RING_BASE bytes are never used for messages: they are the scratch space for the 2 byte kBlob header
// that is created in front of a batch of messages, so a blob can be sent directly from the ring without copying.
// The size is the same as the old host_buffer (70 * 80 bytes) plus these 2 bytes.
// ---------------------------------------------------------------------------------------------
#define RING_BASE           2
#define RING_GUARD          2   // free bytes that are always kept in front of the oldest unreleased data (blob header)
#define RING_SIZE           (HOST_QUEUE_SIZE * 80 + RING_BASE)

typedef struct
{
    uint32_t  start;  // private: start of the reserved region
    uint32_t  end;    // private: end   of the reserved region
    uint32_t  epoch;  // private: ring epoch at the time of reservation (a reset in between invalidates the reservation)
} kRingToken;

// All positions are byte offsets in data[]. Order of positions: rel <= snd <= cm <= wr (cyclic).
// The Cortex-M cores are single core: the pointers are only modified while interrupts are disabled (ring_lock()),
// the message bytes in a reserved region are written with interrupts enabled.
typedef struct
{
    uint8_t   data[RING_SIZE];
    __IO uint32_t wr;        // private: next free byte (reserve pointer)
    __IO uint32_t cm;        // private: all bytes before cm (up to snd) are committed and can be sent. An uncommitted region blocks the reader here.
    __IO uint32_t snd;       // private: next message to be sent
    __IO uint32_t rel;       // private: oldest byte that is not yet free = start of the transfer in progress (== snd if none)
    __IO uint32_t inf_end;   // private: end of the transfer in progress
    __IO uint32_t end_mark;  // private: valid if wrapped: the data in the tail ends here, the reader continues at RING_BASE
    __IO uint32_t done_s;    // private: region that has been committed out of order (writer in interrupt interrupted a writer in the main loop)
    __IO uint32_t done_e;    // private
    __IO uint32_t epoch;     // private: incremented on each reset
    __IO bool     wrapped;   // private: the writer has wrapped around and is in front of rel (data in tail + head)
    __IO bool     inflight;  // private: a USB IN transfer is reading from the ring
    __IO bool     done_valid;// private
    __IO bool     full;      // read only: a message did not fit and has been dropped. Reported in buf_process()
} kRing;

typedef struct 
{
    // Currently a USB packet is sent to the host --> wait until the bus is free for the next packet.
    __IO bool  TxBusy;
    // Send a Zero Length Packet after the IN transfer
    __IO bool  SendZLP;
    // opt-in stream mode: skip the ZLP if the next data is already pending
    __IO bool  SkipZLP;
    // The USB OUT endpoint NAKs the host because frames from the host are pending (back-pressure)
    __IO bool  RxPaused;
    // The buffer that comes first if both receive buffers are pending
    __IO uint8_t OutHead;
    
    // This was totally wrong in the legacy firmware.
    // They used only one pool buffer for everything.
    // If you sent more than 64 messages to the CAN bus, but no ACK was received, the buffer got full.
    // The sloppy firmware did not even set an error flag.
    // But even if it would, it would have been useless, because if the one and only buffer is full,
    // not even an error message could be sent to the host.
    // So the adapter simply stopped responding and was dead.
    // Addionally due to another bug it could even crash when the buffer got full.
    kTxRing           tx_ring;   // Tx frames to CAN bus (replaces can_buffer and can_fifo)
    kRing             ring;      // USB IN byte ring buffer (replaces host_buffer)
       
    // ATTENTION:
    // The legacy Candlelight firmware from Github was competely buggy.
    // Instead of these fix buffers they used pointers to the ringbuffer which is totally wrong.
    // The result was an adapter not sending anymore and even crashes when the buffer got full!
    // Nobody ever noticed that because of a complete lack of proper error handling.
    // The legacy firmware did not even set an error flag when a buffer overflow occurred.
    // to_host_buf has been removed: USB IN data is sent directly from the ring buffer without copying.
    uint8_t  from_host_buf[2][MAX_BLOB_SIZE]; // stores USB OUT data after reception     (fixed by ElmüSoft)
    kOutBuf  out[2];                          // state of from_host_buf
    
}  __attribute__ ((aligned (4))) buf_class;

// ----------------------------------------------------------------------------------------

void buf_init();
void buf_process(uint8_t channel, uint32_t tick_now);
void buf_clear_fifos(uint8_t channel, bool clear_can, bool clear_host);
void buf_store_error(uint8_t channel);
bool buf_out_drain          (uint8_t ep_channel);
void buf_out_discard        (uint8_t ep_channel);
bool buf_store_tx_packet   (uint8_t channel, FDCAN_TxHeaderTypeDef* tx_header, uint8_t* tx_data);
void buf_store_rx_packet   (uint8_t channel, FDCAN_RxHeaderTypeDef* rx_header, uint8_t* rx_data);
bool buf_rx_fifo0_direct   (uint8_t channel, FDCAN_HandleTypeDef* hfdcan, FDCAN_RxHeaderTypeDef* rx_header);
bool buf_has_pending       (buf_class* usb_buf);
void buf_release_inflight  (buf_class* usb_buf);
void buf_store_tx_echo     (uint8_t channel, FDCAN_TxEventFifoTypeDef* tx_event);
bool buf_store_host_packet (uint8_t channel, void* packet, int size);
buf_class* buf_get_instance(uint8_t channel);
     
