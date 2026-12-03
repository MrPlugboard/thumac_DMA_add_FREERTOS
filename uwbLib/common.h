#ifndef _COMMON
#define _COMMON

#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "thuwb_int.h"

//#ifndef UINT8
//#define UINT8
//typedef uint8_t uint8;
//#endif

//#ifndef UINT16
//#define UINT16
//typedef uint16_t uint16;
//#endif

//#ifndef UINT32
//#define UINT32
//typedef uint32_t uint32;
//#endif

//#ifndef UINT64
//#define UINT64
//typedef uint64_t uint64;
//#endif

//#ifndef INT8
//#define INT8
//typedef int8_t int8;
//#endif

//#ifndef INT16
//#define INT16
//typedef int16_t int16;
//#endif

//#ifndef INT32
//#define INT32
//typedef int32_t int32;
//#endif

//#ifndef INT64
//#define INT64
//typedef int64_t int64;
//#endif

#define C_SPEED               299792458.0
// #define ANALOG_DELAY_TICK     16412
#define TICK_PER_MS           63897600ULL
#define TICK_PER_US           63898ULL
#define TICK_MAX              1099511627776LL
#define DEV_ID                3
#define DEV_NUM								20
/* Define LOW_BIT_RATE for 850 kbps; the default air data rate is 6.8 Mbps. */
#define SELECT_MSG_TYPE				REPORT_TO_HUA2
#define COMM_PKG_MIN_SIZE			48
#define USE_DMA               1
#define UART_RING_BUF_RX_LEN 128
#define UWB_PACKET_SIZE 544
#define IMU_PACKET_SIZE 220
#define IMU_SINGLE_PACKET_SIZE 22
#define UARTE_IMU_TIME_MS 10
#define IMU_INTER_READ_MODE // 10 ms IMU sampling; UART transmits complete frames

//#if (DEV_ID == 1)
//#define PDOA_ADJ_1 5678
//#define PDOA_ADJ_2 ( 0 - 6302 )
//#elif (DEV_ID == 3)
//#define PDOA_ADJ_1 5895
//#define PDOA_ADJ_2 ( 0 - 6178 )
//#elif ( DEV_ID == 6 )
//#define PDOA_ADJ_1 4236
//#define PDOA_ADJ_2 ( 0 - 6722 )
//#elif ( DEV_ID == 9 )
//#define PDOA_ADJ_1 4462
//#define PDOA_ADJ_2 ( 0 - 6178 )
//#else
#define PDOA_ADJ_1 4462
#define PDOA_ADJ_2 ( 0-6178 )
//#endif
#define PDOA_ROUND 						6434

#define RING_BUF_SIZE					256

typedef struct
{
	short      pdoa1;
	short      pdoa2;
	short      pdoa3;
	float aoa[360];
	char       SN[14];
    char       HW[16];
    short      id;
    short      antSpace[3];
    short      rangeCoef;
    short      aoaOffset;
    short      aoaCoef[37];
    float      aoaCoefK[36];

	char	   pose_static;	// Indicating whether the node is static - WM, 20230927.
	float 	   pos[ 3 ];	
	float	   att[ 3 ];	
}uwb_config_t;

//typedef struct
//{
//		uint16 head;
//		uint16 tail;
//		uint8  full;
//		uint8  data[ RING_BUF_SIZE ];
//} RingBuffer, *RingBufferPtr;

//static inline void ring_buffer_push( RingBufferPtr ring_buffer_ptr, uint8* data_ptr, uint8 data_len )
//{
//		if( !ring_buffer_ptr || !data_ptr || data_len == 0 ) return;
//	
//		uint8 i;
//		for( i = 0; i < data_len; i++ )
//		{
//				if( ring_buffer_ptr->full == 1 && ring_buffer_ptr->head == ring_buffer_ptr->tail )
//				{
//						uint16 next = ( ring_buffer_ptr->tail == RING_BUF_SIZE - 1 ) ? 0 : ( ring_buffer_ptr->tail + 1 );
//						ring_buffer_ptr->data[ next ] = data_ptr[ i ];
//						ring_buffer_ptr->head = ring_buffer_ptr->tail = next;
//				}
//				else
//				{
//						uint16 next = ( ring_buffer_ptr->tail == RING_BUF_SIZE - 1 ) ? 0 : ( ring_buffer_ptr->tail + 1 );
//						ring_buffer_ptr->data[ next ] = data_ptr[ i ];
//						ring_buffer_ptr->tail = next;
//						if( ring_buffer_ptr->head == ring_buffer_ptr->tail ) ring_buffer_ptr->full = 1;
//				}
//		}
//}

//static inline void ring_buffer_pop( RingBufferPtr ring_buffer_ptr, uint8* data_ptr, uint8 data_len )
//{
//		if( !ring_buffer_ptr || !data_ptr || data_len == 0 ) return;
//		uint8 i;
//		for( i = 0; i < data_len && !( ring_buffer_ptr->head == ring_buffer_ptr->tail && ring_buffer_ptr->full == 0 ); i++ )
//		{
//				data_ptr[ i ] = ring_buffer_ptr->data[ ring_buffer_ptr->head ];
//				ring_buffer_ptr->head = ( ring_buffer_ptr->head == RING_BUF_SIZE - 1 ) ? 0 : ( ring_buffer_ptr->head + 1 );
//				ring_buffer_ptr->full = 0;
//		}
//}

static inline int64 stamp_minus( int64 a, int64 b )
{
    if( a > b )
    {
        return ( ( a - b ) < ( TICK_MAX + b - a ) ) ? ( a - b ) : ( a - b - TICK_MAX );
    }
    else if( a < b )
    {
        return ( ( b - a ) < ( TICK_MAX + a - b ) ) ? ( a - b ) : ( a - b + TICK_MAX );
    }
    else return 0;
}

static inline int64 stamp_mod( int64 a, int64 r )
{
    if( r < 0 ) return a;
    while( a > ( r >> 1 ) )
    {
            a -= r;
    }
    while( a < ( -1 * ( r >> 1 ) ) )
    {
            a += r;
    }
    return a;
}

static inline int64 stamp_add( int64 a, int64 b )
{
	return ( ( a + b ) >= TICK_MAX ) ? ( a + b - TICK_MAX ) : ( a + b );
}

static inline uint8 cascaded_xor( uint8* start_addr, uint16 len )
{
	uint8 res = ( *start_addr );
	if( len == 1 ) return res;
	else
	{
		uint16 i = 1;
		for( i = 1; i < len; i++ )
		{
			res = ( res ^ ( *( start_addr + i ) ) );
		}
		return res;
	}
}

static inline uint8 cascaded_add( uint8* start_addr, uint16 len )
{
	uint32 res = ( *start_addr );
	if( len == 1 ) return res & 0x000000ff;
	else
	{
		uint16 i = 1;
		for( i = 1; i < len; i++ )
		{
			res = ( res + ( *( start_addr + i ) ) );
		}
		return res & 0x000000ff;
	}
}

static inline int16 adjust_pdoa( int16 raw, int16 adj, int16 round )
{
	int16 res = raw + adj;
	if( res > round ) res -= 2 * round;
	if( res < ( -1 * round ) ) res += 2 * round;
	return res;
}

static inline void adjust_pdoas( int16* pdoa1_ptr, int16* pdoa2_ptr, int16 pdoa1_adj, int16 pdoa2_adj )
{
    int16 pdoa1 = *pdoa1_ptr;
    int16 pdoa2 = *pdoa2_ptr;

    pdoa1 += pdoa1_adj;
    pdoa2 += pdoa2_adj;

    while( pdoa1 > PDOA_ROUND ) pdoa1 -= 2 * PDOA_ROUND;
    while( pdoa2 > PDOA_ROUND ) pdoa2 -= 2 * PDOA_ROUND;
    while( pdoa1 < ( -1 * PDOA_ROUND ) ) pdoa1 += 2 * PDOA_ROUND;
    while( pdoa2 < ( -1 * PDOA_ROUND ) ) pdoa2 += 2 * PDOA_ROUND;
    
    if( ( pdoa1 - pdoa2 ) > PDOA_ROUND )
    {
        if( ( ( PDOA_ROUND - pdoa1 ) < ( pdoa2 + PDOA_ROUND ) ) && ( pdoa1 > 5700 ) )
        {
            pdoa1 -= 2 * PDOA_ROUND;
        }
        else if( ( ( PDOA_ROUND - pdoa1 ) > ( pdoa2 + PDOA_ROUND ) ) && ( pdoa2 < (-1*5700) ) )
        {
            pdoa2 += 2 * PDOA_ROUND;
        }
    }

    if( ( pdoa2 - pdoa1 ) > PDOA_ROUND )
    {
        if( ( ( PDOA_ROUND - pdoa2 ) < ( pdoa1 + PDOA_ROUND ) ) && ( pdoa2 > 5700 ) )
        {
            pdoa2 -= 2 * PDOA_ROUND;
        }
        else if( ( ( PDOA_ROUND - pdoa2 ) > ( pdoa1 + PDOA_ROUND ) ) && ( pdoa1 < (-1*5700) ) )
        {
            pdoa1 += 2 * PDOA_ROUND;
        }
    }

    *pdoa1_ptr = pdoa1;
    *pdoa2_ptr = pdoa2;

    return;
}

static inline void raw_pdoa_to_azi_elev( int16 raw_pdoa1, int16 raw_pdoa2, double* azimuth_ptr, double* elevation_ptr, int16 pdoa1_adj, int16 pdoa2_adj )
{
		adjust_pdoas( &raw_pdoa1, &raw_pdoa2, pdoa1_adj, pdoa2_adj );
		
		double pdoa1r = (double)raw_pdoa1 / PDOA_ROUND * 3.1415926535;
		double pdoa2r = (double)raw_pdoa2 / PDOA_ROUND * 3.1415926535;
	
		double cos_elev_sin_azi = -0.477464 * pdoa1r;
		double cos_elev_cos_azi = 0.275664 * pdoa1r -0.551328 * pdoa2r;
        if( azimuth_ptr != NULL )
		*azimuth_ptr = -atan2( cos_elev_sin_azi, cos_elev_cos_azi ) / 3.1415926535 * 180;
        if( elevation_ptr != NULL )
		*elevation_ptr = acos( sqrt( cos_elev_sin_azi * cos_elev_sin_azi + cos_elev_cos_azi * cos_elev_cos_azi ) ) / 3.1415926535 * 180;
//	
//		double pdoa12 = pdoa1r - pdoa2r;
//	
//		*azimuth_ptr = 180 - (atan2( sqrt(3) * pdoa1r, 2 * pdoa2r - pdoa1r ))/3.1415926535*180;
//		if( *azimuth_ptr > 180 ) *azimuth_ptr -= 360;
//		if( *azimuth_ptr < -180 ) *azimuth_ptr += 360;
//		double cos_elev = sqrt( ( pdoa1r * pdoa1r + pdoa2r * pdoa2r + pdoa12 * pdoa12 ) * 2. / 3. ) * 3. / 2. / 3.1415926535f;
//		*elevation_ptr = acos( sqrt( pdoa1r * pdoa1r + ( pdoa2r + pdoa12 ) * ( pdoa2r + pdoa12 ) / 3 ) / 2 / 3.1415926535 * 3 ) / 3.1415926535 * 180;
//		*elevation_ptr = acos( cos_elev >= 1 ? 1 : cos_elev ) / 3.1415926535f * 180.;
	
		return;
}

static inline void pdoa_to_azi_elev( int16 pdoa1, int16 pdoa2, double* azimuth_ptr, double* elevation_ptr )
{	
		double pdoa1r = (double)pdoa1 / PDOA_ROUND * 3.1415926535;
		double pdoa2r = (double)pdoa2 / PDOA_ROUND * 3.1415926535;
	
		double cos_elev_sin_azi = -0.477464 * pdoa1r;
		double cos_elev_cos_azi = 0.275664 * pdoa1r -0.551328 * pdoa2r;
        if( azimuth_ptr != NULL )
		*azimuth_ptr = -atan2( cos_elev_sin_azi, cos_elev_cos_azi ) / 3.1415926535 * 180;
        if( elevation_ptr != NULL )
		*elevation_ptr = acos( sqrt( cos_elev_sin_azi * cos_elev_sin_azi + cos_elev_cos_azi * cos_elev_cos_azi ) ) / 3.1415926535 * 180;
//	
//		double pdoa12 = pdoa1r - pdoa2r;
//	
//		*azimuth_ptr = 180 - (atan2( sqrt(3) * pdoa1r, 2 * pdoa2r - pdoa1r ))/3.1415926535*180;
//		if( *azimuth_ptr > 180 ) *azimuth_ptr -= 360;
//		if( *azimuth_ptr < -180 ) *azimuth_ptr += 360;
//		double cos_elev = sqrt( ( pdoa1r * pdoa1r + pdoa2r * pdoa2r + pdoa12 * pdoa12 ) * 2. / 3. ) * 3. / 2. / 3.1415926535f;
//		*elevation_ptr = acos( sqrt( pdoa1r * pdoa1r + ( pdoa2r + pdoa12 ) * ( pdoa2r + pdoa12 ) / 3 ) / 2 / 3.1415926535 * 3 ) / 3.1415926535 * 180;
//		*elevation_ptr = acos( cos_elev >= 1 ? 1 : cos_elev ) / 3.1415926535f * 180.;
	
		return;
}

static inline int64 read_data_from_buffer( uint8* buf, uint8 len )
{
    int64 res = 0;
    uint8 i;
    for( i = 0; i < len; i++ )
    {
        res += ( ( *( buf + i ) ) << i );
    }
    return res;
}

static inline void global_mutex_on()
{
    __asm("CPSID  I");
}

static inline void global_mutex_off()
{
    __asm("CPSIE  I");
}

#endif
