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

// If 3 Tx messages are in the Tx FIFO of the processor while 64 more Tx messages are in list_to_host, we have 67 messages waiting for an ACK.
// If now another adapter is opened and acknowledges them all we are flooded with 67 Tx events to be sent to the host.
// So the host buffer should be larger than the CAN buffer to avoid error APP_UsbInOverflow.
#define CAN_QUEUE_SIZE      64
#define HOST_QUEUE_SIZE     70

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
    uint8_t*   Buffer;   // private, fix! 
    int        ElemSize; // private, fix! The size of one element in Buffer in bytes
    int        MaxCount; // private, fix! The maximum count of elements that Buffer can store
    int        ReadIdx;  // private!      The read index in Buffer
    __IO int   Count;    // read only!    The count of elements that are currently stored in Buffer    
    __IO bool  IsFull;   // read only!    Interrupt-safe reading FIFO status. This error is reported in buf_process()
    __IO bool  IsEmpty;  // read only!    Interrupt-safe reading FIFO status
} kFifo;

// sent to CAN bus
typedef struct 
{
    FDCAN_TxHeaderTypeDef header;  
    uint8_t               data[64];   
} kCanFrameObject;

typedef struct 
{
    // Currently a USB packet is sent to the host --> wait until the bus is free for the next packet.
    __IO bool  TxBusy;
    // Send a Zero Length Packet after the IN transfer
    __IO bool  SendZLP;
    // opt-in stream mode: skip the ZLP if the next data is already pending
    __IO bool  SkipZLP;
    // The USB OUT endpoint NAKs the host because the CAN Tx FIFO is full (back-pressure)
    __IO bool  RxPaused;
    
    // This was totally wrong in the legacy firmware.
    // They used only one pool buffer for everything.
    // If you sent more than 64 messages to the CAN bus, but no ACK was received, the buffer got full.
    // The sloppy firmware did not even set an error flag.
    // But even if it would, it would have been useless, because if the one and only buffer is full,
    // not even an error message could be sent to the host.
    // So the adapter simply stopped responding and was dead.
    // Addionally due to another bug it could even crash when the buffer got full.
    kCanFrameObject   can_buffer [CAN_QUEUE_SIZE];
    kRing             ring;      // USB IN byte ring buffer (replaces host_buffer)
    kFifo             can_fifo;  // manage can_buffer
       
    // ATTENTION:
    // The legacy Candlelight firmware from Github was competely buggy.
    // Instead of these fix buffers they used pointers to the ringbuffer which is totally wrong.
    // The result was an adapter not sending anymore and even crashes when the buffer got full!
    // Nobody ever noticed that because of a complete lack of proper error handling.
    // The legacy firmware did not even set an error flag when a buffer overflow occurred.
    // to_host_buf has been removed: USB IN data is sent directly from the ring buffer without copying.
    uint8_t  from_host_buf[MAX_BLOB_SIZE]; // stores USB OUT data after reception     (fixed by ElmüSoft)   
    
}  __attribute__ ((aligned (4))) buf_class;

// ----------------------------------------------------------------------------------------

void buf_init();
void buf_process(uint8_t channel, uint32_t tick_now);
void buf_clear_fifos(uint8_t channel, bool clear_can, bool clear_host);
void buf_store_error(uint8_t channel);
void buf_store_can_frame_blob(uint8_t channel, uint8_t* can_frame);
bool buf_store_tx_packet   (uint8_t channel, FDCAN_TxHeaderTypeDef* tx_header, uint8_t* tx_data);
void buf_store_rx_packet   (uint8_t channel, FDCAN_RxHeaderTypeDef* rx_header, uint8_t* rx_data);
bool buf_rx_fifo0_direct   (uint8_t channel, FDCAN_HandleTypeDef* hfdcan, FDCAN_RxHeaderTypeDef* rx_header);
bool buf_has_pending       (buf_class* usb_buf);
void buf_release_inflight  (buf_class* usb_buf);
void buf_store_tx_echo     (uint8_t channel, FDCAN_TxEventFifoTypeDef* tx_event);
bool buf_store_host_packet (uint8_t channel, void* packet, int size);
bool buf_can_accept_from_host(uint8_t channel);
buf_class* buf_get_instance(uint8_t channel);
     
