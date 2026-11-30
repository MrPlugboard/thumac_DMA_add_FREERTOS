/* Copyright
 */
#ifndef RING_BUFFER_H_
#define RING_BUFFER_H_
   
/* 
 * Include Files
 */
#include <string.h>
#include <stdlib.h>

#ifdef __cplusplus
 extern "C" {
#endif

/* 
 * Defines
 */
typedef unsigned long long uint64_t;
typedef unsigned int   uint32_t;
typedef unsigned short uint16_t;
typedef unsigned char  uint8_t;

#define RING_BUFFER_UNINITIALIZED 0
#define RING_BUFFER_INITIALIZED   1

#define RING_BUFFER_OK            0
#define RING_BUFFER_ERROR         1
#define RING_BUFFER_MEMORY_ERROR  2
#define RING_BUFFER_SIZE_MISMATCH 3
#define RING_BUFFER_EMPTY         4
#define RING_BUFFER_FULL          5

#define RING_BUFFER_STATIC_TYPE 0
#define RING_BUFFER_MALLOC_TYPE 1

/* 
 * Structures
 */
typedef struct _ring_buffer
{
 //State
 uint8_t state; 
 uint8_t type;
  
 //Ring buffer variables
 uint8_t *entries;
 uint32_t max_entries;
 uint32_t entry_size;
 
 uint32_t volatile position;
 uint32_t volatile current_count;
 
 //Stats
 uint32_t volatile total_entries_written;
 uint32_t volatile total_entries_read;
 uint32_t volatile total_overruns; 
}RingBuffer;

/* 
 * External Function Prototypes
 */
uint16_t RingBufferInitStatic(RingBuffer *buffer, uint8_t *data_buffer_ptr, uint32_t max_entries, uint32_t entry_size);
uint16_t RingBufferInitMalloc(RingBuffer *buffer, uint32_t max_entries, uint32_t entry_size);

uint32_t RingBufferCount(RingBuffer *buffer);
uint32_t RingBufferRemainingEntries(RingBuffer *buffer);
uint16_t RingBufferFlush(RingBuffer *buffer);

uint16_t RingBufferWrite(RingBuffer *buffer, uint8_t *entry, uint32_t num_bytes);
uint16_t RingBufferWriteMulti(RingBuffer *buffer, uint8_t *entry_buff, uint32_t num_entries, uint32_t *num_written);

uint16_t RingBufferRead(RingBuffer *buffer, uint8_t *entry, uint32_t max_bytes);
uint16_t RingBufferReadMulti(RingBuffer *buffer, uint8_t *entry_buff, uint32_t entry_buff_size, uint32_t num_requested, uint32_t *num_read);

uint16_t RingBufferLookaheadRead(RingBuffer *buffer, uint32_t offset, uint8_t *entry, uint32_t max_bytes);
uint16_t RingBufferLookaheadReadMulti(RingBuffer *buffer, uint32_t offset, uint8_t *entry_buff, uint32_t entry_buff_size, uint32_t num_requested, uint32_t *num_read);

uint32_t RingBufferCopy(RingBuffer *to, RingBuffer *from, uint32_t num_entries);
uint32_t RingBufferLookaheadCopy(RingBuffer *to, uint32_t offset, RingBuffer *from, uint32_t num_entries);
uint16_t RingBufferConsumeEntries(RingBuffer *buffer, uint32_t num_entries);

uint8_t *RingBufferGetFirstElementPtr(RingBuffer *buffer); 
uint16_t RingBufferRemoveFirstElement(RingBuffer *buffer); 

uint8_t *RingBufferGetAvailableElementPtr(RingBuffer *buffer); 
uint16_t RingBufferIncrementCount(RingBuffer *buffer); 

uint16_t RingBufferMallocFree(RingBuffer *buffer);

/* 
 * Internal Function Prototypes
 */
void __RingBufferReset(RingBuffer *buffer);


#ifdef __cplusplus
}
#endif





#endif // #ifndef RING_BUFFER_H_
