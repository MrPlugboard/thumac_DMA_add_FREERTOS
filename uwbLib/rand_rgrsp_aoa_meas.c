#include "common.h"
#include "rand_rgrsp_type.h"
#include "rand_rgrsp_frame_cnt.h"

#define RAND_RGRSP_PDOA_FLIP_THRESHOLD          5700

static RandRgrspAoaMeasEg rand_rgrsp_aoa_meas_eg;

static void rand_rgrsp_adj_2_pdoa( int16* pdoa1_ptr, int16* pdoa2_ptr, int16 pdoa1_adj, int16 pdoa2_adj )
{
    if( pdoa1_ptr == NULL || pdoa2_ptr == NULL ) return;

    int16 pdoa1 = *pdoa1_ptr;
    int16 pdoa2 = *pdoa2_ptr;
	
		if( pdoa1 == 0 || pdoa2 == 0 ) 
		{
				*pdoa1_ptr = 0;
				*pdoa2_ptr = 0;
				return;
		}

    pdoa1 -= pdoa1_adj;
    pdoa2 -= pdoa2_adj;

    while( pdoa1 > PDOA_ROUND ) pdoa1 -= 2 * PDOA_ROUND;
    while( pdoa2 > PDOA_ROUND ) pdoa2 -= 2 * PDOA_ROUND;
    while( pdoa1 < ( -1 * PDOA_ROUND ) ) pdoa1 += 2 * PDOA_ROUND;
    while( pdoa2 < ( -1 * PDOA_ROUND ) ) pdoa2 += 2 * PDOA_ROUND;
    
    if( ( pdoa1 - pdoa2 ) > PDOA_ROUND )
    {
        if( ( ( PDOA_ROUND - pdoa1 ) < ( pdoa2 + PDOA_ROUND ) ) && ( pdoa1 > RAND_RGRSP_PDOA_FLIP_THRESHOLD ) )
        {
            pdoa1 -= 2 * PDOA_ROUND;
        }
        else if( ( ( PDOA_ROUND - pdoa1 ) > ( pdoa2 + PDOA_ROUND ) ) && ( pdoa2 < (-1*RAND_RGRSP_PDOA_FLIP_THRESHOLD) ) )
        {
            pdoa2 += 2 * PDOA_ROUND;
        }
    }

    if( ( pdoa2 - pdoa1 ) > PDOA_ROUND )
    {
        if( ( ( PDOA_ROUND - pdoa2 ) < ( pdoa1 + PDOA_ROUND ) ) && ( pdoa2 > RAND_RGRSP_PDOA_FLIP_THRESHOLD ) )
        {
            pdoa2 -= 2 * PDOA_ROUND;
        }
        else if( ( ( PDOA_ROUND - pdoa2 ) > ( pdoa1 + PDOA_ROUND ) ) && ( pdoa1 < (-1*RAND_RGRSP_PDOA_FLIP_THRESHOLD) ) )
        {
            pdoa1 += 2 * PDOA_ROUND;
        }
    }

    *pdoa1_ptr = pdoa1;
    *pdoa2_ptr = pdoa2;

    return;
}

static void rand_rgrsp_window_filter_pdoa( int16* pdoa1_win_ptr, int16* pdoa2_win_ptr, uint32 win_len )
{
    if( pdoa1_win_ptr == NULL || pdoa2_win_ptr == NULL || win_len <= 0 ) return;

    int16 curr_pdoa1_val = pdoa1_win_ptr[ win_len - 1 ];
    int16 curr_pdoa2_val = pdoa2_win_ptr[ win_len - 1 ];

    if( curr_pdoa1_val == 0 || curr_pdoa2_val == 0 ) return;

    uint32 pdoa1_flip_cnt = 0;
    uint32 pdoa2_flip_cnt = 0;
    uint32 valid_pdoa_cnt = 0;

    int32 i;
    for( i = win_len - 2; i >= 0; i-- )
    {
        if( pdoa1_win_ptr[ i ] != 0 && pdoa2_win_ptr[ i ] != 0 )
        {
            valid_pdoa_cnt++;

            if( abs( pdoa1_win_ptr[ i ] - curr_pdoa1_val ) > PDOA_ROUND ) pdoa1_flip_cnt++;
            if( abs( pdoa2_win_ptr[ i ] - curr_pdoa2_val ) > PDOA_ROUND ) pdoa2_flip_cnt++;
        }
    }

    if( ( pdoa1_flip_cnt << 1 ) > valid_pdoa_cnt ) 
    {
        if( curr_pdoa1_val > 0 ) pdoa1_win_ptr[ win_len - 1 ] -= 2 * PDOA_ROUND;
        else pdoa1_win_ptr[ win_len - 1 ] += 2 * PDOA_ROUND;
    }

    if( ( pdoa2_flip_cnt << 1 ) > valid_pdoa_cnt ) 
    {
        if( curr_pdoa2_val > 0 ) pdoa2_win_ptr[ win_len - 1 ] -= 2 * PDOA_ROUND;
        else pdoa2_win_ptr[ win_len - 1 ] += 2 * PDOA_ROUND;
    }
}

void rand_rgrsp_aoa_meas_init( RandRgrspNodePtr node_ptr )
{
    if( node_ptr == NULL ) return;
    memset( ( void* )&rand_rgrsp_aoa_meas_eg, 0, sizeof( RandRgrspAoaMeasEg ) );
}

void rand_rgrsp_aoa_meas_next_spfrm( RandRgrspNodePtr node_ptr )
{
    if( node_ptr == NULL ) return;

    uint8 i;
    for( i = 0; i < RAND_RGRSP_PDOA_WIN_LEN - 1; i++ )
    {
        memcpy( ( void* )&rand_rgrsp_aoa_meas_eg.pdoa1_window[ i ], ( void* )&rand_rgrsp_aoa_meas_eg.pdoa1_window[ i + 1 ], 
        RAND_RGRSP_SLOT_NUM * sizeof( int16 ) );
        memcpy( ( void* )&rand_rgrsp_aoa_meas_eg.pdoa2_window[ i ], ( void* )&rand_rgrsp_aoa_meas_eg.pdoa2_window[ i + 1 ], 
        RAND_RGRSP_SLOT_NUM * sizeof( int16 ) );
    }

    memset( ( void* )&rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ], 0, 
    RAND_RGRSP_SLOT_NUM * sizeof( int16 ) );
    memset( ( void* )&rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ], 0, 
    RAND_RGRSP_SLOT_NUM * sizeof( int16 ) );
}

void rand_rgrsp_update_pdoa( RandRgrspNodePtr node_ptr, uint8 pdoa_id, int16 raw_pdoa_val, int16 pdoa1_adj, int16 pdoa2_adj )
{
    if( node_ptr == NULL ) return;

    if( pdoa_id == 1 )
		{
        rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = raw_pdoa_val;
			
				if( rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] != 0 )
        {
            rand_rgrsp_adj_2_pdoa( &rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ],
                                   &rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ],
                                   pdoa1_adj, pdoa2_adj );

            // int16 pdoa1_win[ RAND_RGRSP_PDOA_WIN_LEN ];
            // int16 pdoa2_win[ RAND_RGRSP_PDOA_WIN_LEN ];
            // uint8 i;
            // for( i = 0; i < RAND_RGRSP_PDOA_WIN_LEN; i++ )
            // {
            //     pdoa1_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa1_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
            //     pdoa2_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa2_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
            // }
            // rand_rgrsp_window_filter_pdoa( pdoa1_win, pdoa2_win, RAND_RGRSP_PDOA_WIN_LEN );


        }
		}
    else if( pdoa_id == 2 )
    {
        rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = raw_pdoa_val;

        if( rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] != 0 )
        {
            rand_rgrsp_adj_2_pdoa( &rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ],
                                   &rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ],
                                   pdoa1_adj, pdoa2_adj );

            // int16 pdoa1_win[ RAND_RGRSP_PDOA_WIN_LEN ];
            // int16 pdoa2_win[ RAND_RGRSP_PDOA_WIN_LEN ];
            // uint8 i;
            // for( i = 0; i < RAND_RGRSP_PDOA_WIN_LEN; i++ )
            // {
            //     pdoa1_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa1_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
            //     pdoa2_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa2_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
            // }
            // rand_rgrsp_window_filter_pdoa( pdoa1_win, pdoa2_win, RAND_RGRSP_PDOA_WIN_LEN );


        }
    }
}

int16 rand_rgrsp_get_pdoa( RandRgrspNodePtr node_ptr, uint8 pdoa_id )
{
	if( pdoa_id == 1 )
	return rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
	else if( pdoa_id == 2 )
	return rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
	return 0;
}

// Remapping raw calced azimuth. Since the slope between the actual and the calced one is not always equal to one.
// calib_ptr points to the memory containing data structures helps perform remapping.
// - WM, 20230908.
double rand_rgrsp_remap_azimuth( double raw_azimuth, void* calib_ptr )
{
//    if( !calib_ptr ) return raw_azimuth;
//    uwb_config_t* uwb_config_ptr = ( uwb_config_t* )calib_ptr;
//    if( uwb_config_ptr->aoaCoef[0] == 0 ) return raw_azimuth;

//    int16 azimuth_to_remap = ( ( int16 )raw_azimuth ) * ( -1 ) + 180; // Inverse to adapt to remap coeffs - WM @ 20230908.
//    if( azimuth_to_remap > 180 ) azimuth_to_remap -= 360;
//    if( azimuth_to_remap < -180 ) azimuth_to_remap += 360;

//    if( azimuth_to_remap < uwb_config_ptr->aoaCoef[0] ) 
//    azimuth_to_remap = uwb_config_ptr->aoaCoef[0];
//    if( azimuth_to_remap > uwb_config_ptr->aoaCoef[36] ) 
//    azimuth_to_remap = uwb_config_ptr->aoaCoef[36];

//    uint8 i;
//    for( i = 0; i < 36; i++ )
//    {
//        if( azimuth_to_remap >= uwb_config_ptr->aoaCoef[i] &&
//            azimuth_to_remap <= uwb_config_ptr->aoaCoef[i + 1] )
//        {
//            azimuth_to_remap = ( int16 )( -180.0f + 10.0f * i + 
//            uwb_config_ptr->aoaCoefK[i] * (float)( azimuth_to_remap - uwb_config_ptr->aoaCoef[i] ) );   // 1st order interpolate - WM, 20230912.
//            break;  // In case of mapped to other region - WM, 20231117.
//        }
//    }

//    azimuth_to_remap *= -1; // Inverse, return to axis whose Z-axis pointing top - WM @ 20230908.
//    azimuth_to_remap += 180;

//    if( azimuth_to_remap < -180 ) azimuth_to_remap += 360;
//    if( azimuth_to_remap > 180 ) azimuth_to_remap -= 360;

//    return (double)azimuth_to_remap;

		
		//version:24-12-11
		uwb_config_t* uwb_config_ptr = ( uwb_config_t* )calib_ptr;
		double azimuth_to_remap = 0;
		int floor_azimuth = 0;
		int azimuth_remap_index=0;
		float decimal =0 ;
		
		if (uwb_config_ptr == NULL || raw_azimuth != raw_azimuth ||
		    raw_azimuth > 1.0e9 || raw_azimuth < -1.0e9) return raw_azimuth;
		raw_azimuth = fmod(raw_azimuth + 180.0, 360.0);
		if (raw_azimuth < 0.0) raw_azimuth += 360.0;
		floor_azimuth = floor(raw_azimuth);
		decimal = raw_azimuth-floor_azimuth;
		azimuth_remap_index = floor_azimuth;
		if(azimuth_remap_index < 359)
		{
			azimuth_to_remap = uwb_config_ptr->aoa[azimuth_remap_index] + (uwb_config_ptr->aoa[azimuth_remap_index+1]-uwb_config_ptr->aoa[azimuth_remap_index])*decimal; 
		}
		else
		{
			azimuth_to_remap = uwb_config_ptr->aoa[azimuth_remap_index] + (uwb_config_ptr->aoa[0]+360.0-uwb_config_ptr->aoa[azimuth_remap_index])*decimal; 
		}
//    
    azimuth_to_remap = uwb_config_ptr->aoaOffset - azimuth_to_remap;
		
		//put back to -180~180
    while (azimuth_to_remap > 180.0) azimuth_to_remap -= 360.0;
    while (azimuth_to_remap < -180.0) azimuth_to_remap += 360.0;
		return azimuth_to_remap;
}

double rand_rgrsp_get_azimuth( RandRgrspNodePtr node_ptr )
{
    if( node_ptr == NULL ) return 0;

    if( rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ] == 0 ||
        rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ] == 0 )
        return 0;

    int16 pdoa1_win[ RAND_RGRSP_PDOA_WIN_LEN ];
    int16 pdoa2_win[ RAND_RGRSP_PDOA_WIN_LEN ];
    uint8 i;
    for( i = 0; i < RAND_RGRSP_PDOA_WIN_LEN; i++ )
    {
        pdoa1_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa1_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
        pdoa2_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa2_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
    }
    rand_rgrsp_window_filter_pdoa( pdoa1_win, pdoa2_win, RAND_RGRSP_PDOA_WIN_LEN );

    int16 pdoa1 = pdoa1_win[ RAND_RGRSP_PDOA_WIN_LEN - 1 ];
    int16 pdoa2 = pdoa2_win[ RAND_RGRSP_PDOA_WIN_LEN - 1 ];

    double pdoa1r = ( (double)pdoa1 ) / PDOA_ROUND * 3.1415926535;
    double pdoa2r = ( (double)pdoa2 ) / PDOA_ROUND * 3.1415926535;

    double cos_elev_sin_azi = -0.477464 * pdoa1r;
    double cos_elev_cos_azi = 0.275664 * pdoa1r -0.551328 * pdoa2r;

    return ( -atan2( cos_elev_sin_azi, cos_elev_cos_azi ) / 3.1415926535 * 180 ); 
}

double rand_rgrsp_get_elevation( RandRgrspNodePtr node_ptr )
{
    if( node_ptr == NULL ) return 0;

    if( rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ] == 0 ||
        rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ] == 0 )
        return 0;

    int16 pdoa1_win[ RAND_RGRSP_PDOA_WIN_LEN ];
    int16 pdoa2_win[ RAND_RGRSP_PDOA_WIN_LEN ];
    uint8 i;
    for( i = 0; i < RAND_RGRSP_PDOA_WIN_LEN; i++ )
    {
        pdoa1_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa1_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
        pdoa2_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa2_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
    }
    rand_rgrsp_window_filter_pdoa( pdoa1_win, pdoa2_win, RAND_RGRSP_PDOA_WIN_LEN );

    int16 pdoa1 = pdoa1_win[ RAND_RGRSP_PDOA_WIN_LEN - 1 ];
    int16 pdoa2 = pdoa2_win[ RAND_RGRSP_PDOA_WIN_LEN - 1 ];

    double pdoa1r = ( (double)pdoa1 ) / PDOA_ROUND * 3.1415926535;
    double pdoa2r = ( (double)pdoa2 ) / PDOA_ROUND * 3.1415926535;

    double cos_elev_sin_azi = -0.477464 * pdoa1r;
    double cos_elev_cos_azi = 0.275664 * pdoa1r -0.551328 * pdoa2r;

    return ( acos( sqrt( cos_elev_sin_azi * cos_elev_sin_azi + cos_elev_cos_azi * cos_elev_cos_azi ) ) / 3.1415926535 * 180 );
}

int8 rand_rgrsp_get_azi_ele( RandRgrspNodePtr node_ptr, double* azi_ptr, double* ele_ptr )
{
    if( node_ptr == NULL )
		{
			*azi_ptr = 0;
			*ele_ptr = 0;
			return -1;
		}

    if( rand_rgrsp_aoa_meas_eg.pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] == 0 ||
        rand_rgrsp_aoa_meas_eg.pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN - 1 ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] == 0 )
		{
            *azi_ptr = 0;
            *ele_ptr = 0;
            return -1;
		}

    int16 pdoa1_win[ RAND_RGRSP_PDOA_WIN_LEN ];
    int16 pdoa2_win[ RAND_RGRSP_PDOA_WIN_LEN ];
    uint8 i;
    for( i = 0; i < RAND_RGRSP_PDOA_WIN_LEN; i++ )
    {
        pdoa1_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa1_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
        pdoa2_win[ i ] = rand_rgrsp_aoa_meas_eg.pdoa2_window[ i ][ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
    }
    rand_rgrsp_window_filter_pdoa( pdoa1_win, pdoa2_win, RAND_RGRSP_PDOA_WIN_LEN );

    int16 pdoa1 = pdoa1_win[ RAND_RGRSP_PDOA_WIN_LEN - 1 ];
    int16 pdoa2 = pdoa2_win[ RAND_RGRSP_PDOA_WIN_LEN - 1 ];

    double pdoa1r = ( (double)pdoa1 ) / PDOA_ROUND * 3.1415926535;
    double pdoa2r = ( (double)pdoa2 ) / PDOA_ROUND * 3.1415926535;

    double cos_elev_sin_azi = -0.477464 * pdoa1r;
    double cos_elev_cos_azi = 0.275664 * pdoa1r -0.551328 * pdoa2r;

    if( azi_ptr != NULL )
    *azi_ptr = -atan2( cos_elev_sin_azi, cos_elev_cos_azi ) / 3.1415926535 * 180;
    if( ele_ptr != NULL )
    *ele_ptr = acos( sqrt( cos_elev_sin_azi * cos_elev_sin_azi + cos_elev_cos_azi * cos_elev_cos_azi ) ) / 3.1415926535 * 180;

    return 0;
}

void rand_rgrsp_aoa_capture(uint8 peer_id, int16 pdoa1[RAND_RGRSP_PDOA_WIN_LEN],
                            int16 pdoa2[RAND_RGRSP_PDOA_WIN_LEN])
{
    uint8 i;
    if (peer_id < 1 || peer_id > RAND_RGRSP_SLOT_NUM) {
        memset(pdoa1, 0, RAND_RGRSP_PDOA_WIN_LEN * sizeof(int16));
        memset(pdoa2, 0, RAND_RGRSP_PDOA_WIN_LEN * sizeof(int16));
        return;
    }
    for (i = 0; i < RAND_RGRSP_PDOA_WIN_LEN; i++) {
        pdoa1[i] = rand_rgrsp_aoa_meas_eg.pdoa1_window[i][FROM_DEVID_TO_INDEX(peer_id)];
        pdoa2[i] = rand_rgrsp_aoa_meas_eg.pdoa2_window[i][FROM_DEVID_TO_INDEX(peer_id)];
    }
}

int8 rand_rgrsp_aoa_from_samples(const int16 pdoa1[RAND_RGRSP_PDOA_WIN_LEN],
                                 const int16 pdoa2[RAND_RGRSP_PDOA_WIN_LEN],
                                 double *azi_ptr, double *ele_ptr)
{
    int16 first[RAND_RGRSP_PDOA_WIN_LEN], second[RAND_RGRSP_PDOA_WIN_LEN];
    double pdoa1r, pdoa2r, x, y;
    if (pdoa1[RAND_RGRSP_PDOA_WIN_LEN - 1] == 0 ||
        pdoa2[RAND_RGRSP_PDOA_WIN_LEN - 1] == 0) return -1;
    memcpy(first, pdoa1, sizeof(first));
    memcpy(second, pdoa2, sizeof(second));
    rand_rgrsp_window_filter_pdoa(first, second, RAND_RGRSP_PDOA_WIN_LEN);
    pdoa1r = (double)first[RAND_RGRSP_PDOA_WIN_LEN - 1] / PDOA_ROUND * 3.1415926535;
    pdoa2r = (double)second[RAND_RGRSP_PDOA_WIN_LEN - 1] / PDOA_ROUND * 3.1415926535;
    x = -0.477464 * pdoa1r;
    y = 0.275664 * pdoa1r - 0.551328 * pdoa2r;
    if (azi_ptr != NULL) *azi_ptr = -atan2(x, y) / 3.1415926535 * 180;
    if (ele_ptr != NULL) *ele_ptr = acos(sqrt(x * x + y * y)) / 3.1415926535 * 180;
    return 0;
}
