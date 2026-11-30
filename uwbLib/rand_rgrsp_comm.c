#include <stdlib.h>
#include <assert.h>

#include "common.h"
#include "rand_rgrsp_type.h"
#include "rand_rgrsp_frame_cnt.h"
#include "rand_rgrsp_comm.h"

#include "ringbuffer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

static SemaphoreHandle_t comm_mutex;

void rand_rgrsp_comm_rtos_init(void)
{
    comm_mutex = xSemaphoreCreateMutex();
    configASSERT(comm_mutex != NULL);
}

static void comm_lock(void)
{
    if (comm_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
        (void)xSemaphoreTake(comm_mutex, portMAX_DELAY);
}

static void comm_unlock(void)
{
    if (comm_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
        (void)xSemaphoreGive(comm_mutex);
}

typedef struct 
{
    RandRgrspCommPackage pkg;
    volatile void* next;
    volatile uint8 already_used;
} RandRgrspCommPkgNode, *RandRgrspCommPkgNodePtr;


RandRgrspCommPkgNodePtr rand_rgrsp_comPackage_tail_ptr = NULL;
RandRgrspCommPkgNodePtr rand_rgrsp_comPackage_head_ptr = NULL;
uint8 rand_rgrsp_comm_dout_buf[ 256 ];   // todo : This buffer have limited space - WM, 20230912.
volatile ring_buf_t rand_rgrsp_comm_dout_ringbuffer = {
    .buf = rand_rgrsp_comm_dout_buf,
    .front = 0,
    .rear = 0,
    .size = 256
};

// Slice and add several packages to list tail - WM, 20230911.
static void rand_rgrsp_comm_put_package_unlocked( rand_rgrsp_dev_id_t target_dev_id,
                                  uint8 length,
                                  uint8* buf )
{
    uint8 remained_length = length;
    uint8* next_data_ptr = buf;
    while( remained_length > 0 )
    {
        RandRgrspCommPkgNodePtr pkg_ptr = ( RandRgrspCommPkgNodePtr )pvPortMalloc( sizeof( RandRgrspCommPkgNode ) );
//        assert( pkg_ptr != NULL );  // Arise intr signal when memory alloc failed - WM, 20230911.
				if( pkg_ptr == NULL ) 
				{
					pkg_ptr = NULL;
					return;	// Just exit when not enough space for package - WM, 20230912.
				}

        pkg_ptr->pkg.target_dev_id = RAND_RGRSP_COMM_BROADCAST_DEVID;   // TODO : All comm pkg are broadcast - WM, 20230927.
        pkg_ptr->pkg.length = ( remained_length >= RAND_RGRSP_COMM_CONTENT_LENGTH ) ? RAND_RGRSP_COMM_CONTENT_LENGTH : remained_length;
        memcpy( ( void* )pkg_ptr->pkg.content, ( void* )next_data_ptr, pkg_ptr->pkg.length * sizeof( uint8 ) );
        pkg_ptr->next = NULL;
        pkg_ptr->already_used = 0;
				next_data_ptr = ( remained_length >= RAND_RGRSP_COMM_CONTENT_LENGTH ) ? ( next_data_ptr + RAND_RGRSP_COMM_CONTENT_LENGTH ) : ( next_data_ptr + remained_length );
        remained_length = ( remained_length >= RAND_RGRSP_COMM_CONTENT_LENGTH ) ? ( remained_length - RAND_RGRSP_COMM_CONTENT_LENGTH ) : 0;
        
        if( rand_rgrsp_comPackage_tail_ptr == NULL )
        {
            // This can only happen upon first init - WM, 20230911.
//            assert( rand_rgrsp_comPackage_head_ptr == NULL );
//						global_mutex_off();
            rand_rgrsp_comPackage_head_ptr = rand_rgrsp_comPackage_tail_ptr = pkg_ptr;
//						global_mutex_on();
        }
        else
        {
//            assert( rand_rgrsp_comPackage_head_ptr != NULL );
//						global_mutex_off();
            rand_rgrsp_comPackage_tail_ptr->next = ( void* )pkg_ptr;
            rand_rgrsp_comPackage_tail_ptr = pkg_ptr;
//						global_mutex_on();
        }
    }
}                                  

// Read one package from list head - WM, 20230911.
static uint8 rand_rgrsp_comm_get_one_package_unlocked( RandRgrspCommPackagePtr target_pkg_buf )
{
    if( rand_rgrsp_comPackage_head_ptr != NULL )
    {
        if( rand_rgrsp_comPackage_head_ptr->already_used == 0 )
        {
            memcpy( ( void* )target_pkg_buf, ( void* )&rand_rgrsp_comPackage_head_ptr->pkg, sizeof( RandRgrspCommPackage ) );
            
            if( rand_rgrsp_comPackage_head_ptr->next != NULL ) 
            {
                RandRgrspCommPkgNodePtr tmp = ( RandRgrspCommPkgNodePtr )rand_rgrsp_comPackage_head_ptr->next;
                vPortFree( ( void* )rand_rgrsp_comPackage_head_ptr );
                rand_rgrsp_comPackage_head_ptr = tmp;
            }
            else
            {
                rand_rgrsp_comPackage_head_ptr->already_used = 1;
            }
        }
        else if( rand_rgrsp_comPackage_head_ptr->next != NULL )
        {
            RandRgrspCommPkgNodePtr tmp = ( RandRgrspCommPkgNodePtr )rand_rgrsp_comPackage_head_ptr->next;
            vPortFree( ( void* )rand_rgrsp_comPackage_head_ptr );
            rand_rgrsp_comPackage_head_ptr = tmp;

//            assert( rand_rgrsp_comPackage_head_ptr->already_used == 0 ); // Next node should be untouched yet - WM, 20230911.

            memcpy( ( void* )target_pkg_buf, ( void* )&rand_rgrsp_comPackage_head_ptr->pkg, sizeof( RandRgrspCommPackage ) );
            if( rand_rgrsp_comPackage_head_ptr->next != NULL ) 
            {
                RandRgrspCommPkgNodePtr tmp = ( RandRgrspCommPkgNodePtr )rand_rgrsp_comPackage_head_ptr->next;
                vPortFree( ( void* )rand_rgrsp_comPackage_head_ptr );
                rand_rgrsp_comPackage_head_ptr = tmp;
            }
            else
            {
                rand_rgrsp_comPackage_head_ptr->already_used = 1;
            }
        }
        else
        {
            return 0;
        }
    }
    else return 0;

    return 1;
}

static enum { HEAD1 = 0, HEAD2, LEN1, LEN2, BODY } state[ RAND_RGRSP_SLOT_NUM - 1 ] = { 0 };   // Each node transmits package unsyncly, therefore requried recording separately - WM, 20230913.
static uint8_t crc[ RAND_RGRSP_SLOT_NUM - 1 ] = { 0 };
static uint16_t len[ RAND_RGRSP_SLOT_NUM - 1 ] = { 0 };
static uint8_t* buf[ RAND_RGRSP_SLOT_NUM - 1 ] = { 0 };
static uint8_t load_cnt[ RAND_RGRSP_SLOT_NUM - 1 ] = { 0 };
static uint8_t lifetime[ RAND_RGRSP_SLOT_NUM - 1 ] = { 0 };

// Called when recv one aframe possibly containing commPkg - WM, 20230912.
void rand_rgrsp_comm_parse( RandRgrspNodePtr node_ptr )
{
    // TODO : allocated memory space should have finite lifetime - WM, 20230913.

    if( !node_ptr ) return;
    rand_rgrsp_frame_type_t frame_type = rand_rgrsp_get_rx_frame_type( node_ptr );
    if( frame_type == RAND_RGRSP_AFRAME_ID_1 || frame_type == RAND_RGRSP_AFRAME_ID_2 )
    {
        rand_rgrsp_dev_id_t pair_dev_id = node_ptr->rx_buf.dev_id;
        uint8 idx = ( pair_dev_id > node_ptr->dev_id ) ? ( pair_dev_id - 2 ) : ( pair_dev_id - 1 );
        RandRgrspAFramePtr aframe_ptr = ( RandRgrspAFramePtr )&node_ptr->rx_buf;
        if( aframe_ptr->aframe_flex_content.comm_package.target_dev_id == node_ptr->dev_id || 
            aframe_ptr->aframe_flex_content.comm_package.target_dev_id == RAND_RGRSP_COMM_BROADCAST_DEVID )
        {
            uint8 i;
            for( i = 0; i < aframe_ptr->aframe_flex_content.comm_package.length; i++ )
            {
                uint8 ch = aframe_ptr->aframe_flex_content.comm_package.content[i];
                switch( state[ idx ] )
                {
					case HEAD1:
							if( ch == 0xeb )
							{
                                crc[ idx ] = 0;
                                len[ idx ] = 0;
                                state[ idx ] = HEAD2;
                                load_cnt[ idx ] = 0;

                                if( buf[ idx ] == NULL ) buf[ idx ] = ( uint8_t* )pvPortMalloc( COMM_PKG_MIN_SIZE << 1 ); // TODO : limited UART input package length - WM, 20230911.
                                if( buf[ idx ] == NULL )
                                {
                                    buf[ idx ] = NULL;
                                    return;
                                }

                                buf[ idx ][ 0 ] = ch;
							}
							break;
					case HEAD2:
							if( ch == 0x90 )
							{
                                state[ idx ] = LEN1;
                                buf[ idx ][ 1 ] = ch;
							}
							else
							{
                                state[ idx ] = HEAD1;
                                if( buf[ idx ] != NULL )
                                { 
                                    vPortFree( ( void* )buf[ idx ] );   // Free as soon as possible to save memory - WM, 20230913.
                                    buf[ idx ] = NULL;  // Set to NULL, to reset lifetime - WM, 20230918.
                                }
							}
							break;
					case LEN1:
							{
                                crc[ idx ] += ch;
                                len[ idx ] += ch;
                                state[ idx ] = LEN2;
                                buf[ idx ][ 2 ] = ch;
							}
							break;
					case LEN2:
							{
                                crc[ idx ] += ch;
                                len[ idx ] += ( ch << 8 );
                                state[ idx ] = BODY;
                                buf[ idx ][ 3 ] = ch;
							}
							break;
					case BODY:
							{
                                load_cnt[ idx ]++;
                                if( load_cnt[ idx ] == len[ idx ] )
                                {
																		buf[ idx ][ load_cnt[ idx ] + 3 ] = ch;
																	
                                    if( crc[ idx ] == ch )
                                    {
                                            ring_buf_put( &rand_rgrsp_comm_dout_ringbuffer, buf[ idx ], len[ idx ] + 4 );
                                            state[ idx ] = HEAD1;
                                            if( buf[ idx ] != NULL ) 
                                            {
                                                vPortFree( ( void* )buf[ idx ] );
                                                buf[ idx ] = NULL;
                                            }
                                    }
                                    else
                                    {
                                            state[ idx ] = HEAD1;
                                            if( buf[ idx ] != NULL )
                                            {
                                                vPortFree( ( void* )buf[ idx ] );
                                                buf[ idx ] = NULL;
                                            }
                                    }
                                }
                                else
                                {
                                    crc[ idx ] += ch;
                                    buf[ idx ][ load_cnt[ idx ] + 3 ] = ch;
                                }
							}
							break;
					default:
							break;
                }
            }
        }
    }
}

#define RAND_RGRSP_MAX_COMMPKG_LIFETIME         30
// Called every superframe, increasing the lifetime of each non-null pkg buffer by one, and remove those have too large lifetime - WM, 20230913.
void rand_rgrsp_comm_remove_old_pkgbuf( RandRgrspNodePtr node_ptr )
{
    if( !node_ptr ) return;

    uint8 i;
    for( i = 0; i < RAND_RGRSP_SLOT_NUM - 1; i++ )
    {
        if( buf[ i ] != NULL ) 
        {
            if( ( lifetime[ i ]++ ) >= RAND_RGRSP_MAX_COMMPKG_LIFETIME )    // Live too long, then reset its state - WM, 20230918.
            {
                vPortFree( ( void* )buf[i] );
                buf[ i ] = NULL;
                state[ i ] = HEAD1;
            }
        }
        else
        {
            lifetime[ i ] = 0;
        }
    }
}

void rand_rgrsp_comm_put_package(rand_rgrsp_dev_id_t target_dev_id,
                                 uint8 length, uint8 *data)
{
    comm_lock();
    rand_rgrsp_comm_put_package_unlocked(target_dev_id, length, data);
    comm_unlock();
}

uint8 rand_rgrsp_comm_get_one_package(RandRgrspCommPackagePtr target_pkg_buf)
{
    uint8 result;
    comm_lock();
    result = rand_rgrsp_comm_get_one_package_unlocked(target_pkg_buf);
    comm_unlock();
    return result;
}
