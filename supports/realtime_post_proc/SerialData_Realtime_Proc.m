clear all;
clc;
close all;

delete( instrfindall );

SerialName = 'COM3';
BaudRate = 115200;
ReadLen = 544 * 2;

MEAS_BUF_LEN = 100;
NODE_NUM = 20;

serial_inst = serial( SerialName );
set( serial_inst, 'BaudRate', BaudRate );
set( serial_inst, 'InputBufferSize', 1560 );
fopen( serial_inst );

figure1 = figure( 1 );
ax1 = axes( figure1 );

figure2 = figure( 2 );
ax2 = axes( figure2 );

figure3 = figure( 3 );
ax3 = axes( figure3 );

figure4 = figure( 4 );
ax4 = axes( figure4 );

figure5 = figure( 5 );
ax5 = axes( figure5 );

figure6 = figure( 6 );
ax6 = axes( figure6 );

raw_azims = zeros( MEAS_BUF_LEN, NODE_NUM );
raw_ranges = zeros( MEAS_BUF_LEN, NODE_NUM );
raw_pdoa1s = zeros( MEAS_BUF_LEN, NODE_NUM );
raw_pdoa2s = zeros( MEAS_BUF_LEN, NODE_NUM );
raw_pair_ranges = zeros( NODE_NUM, NODE_NUM, MEAS_BUF_LEN );
raw_meas_rec_cnt = 0;


while 1
    raw_data = fread( serial_inst, ReadLen, 'uint8' );
    if numel( raw_data ) ~= ReadLen
        continue;
    end

    [ positions, ranges, pair_ranges, azims, pdoa1s, pdoa2s, start_index ] = proc_raw_data_hua2( raw_data );
    
    if numel( ranges ) ~= NODE_NUM
        continue;
    end
    
    if start_index ~= 0
        cla( ax1 );
        if numel( positions ) > 0 
            plot( ax1, positions( 1, : ), positions( 2, : ), 'r*' );
        end
        xlim( ax1, [ -6, 6 ] );
        ylim( ax1, [ -6, 6 ] );

        if raw_meas_rec_cnt < MEAS_BUF_LEN
            raw_meas_rec_cnt = raw_meas_rec_cnt + 1;
            raw_ranges( raw_meas_rec_cnt, : ) = ranges( : );
            raw_azims( raw_meas_rec_cnt, : ) = azims( : );
%             raw_azims( raw_meas_rec_cnt, : ) = from_pdoas_to_aoa( pdoa1s, pdoa2s );
            raw_pdoa1s( raw_meas_rec_cnt, : ) = pdoa1s( : );
            raw_pdoa2s( raw_meas_rec_cnt, : ) = pdoa2s( : );
            raw_pair_ranges( :, :, raw_meas_rec_cnt ) = pair_ranges;
        else
            raw_ranges( 1 : end - 1, : ) = raw_ranges( 2 : end, : );
            raw_azims( 1 : end - 1, : ) = raw_azims( 2 : end, : );
            raw_pdoa1s( 1 : end - 1, : ) = raw_pdoa1s( 2 : end, : );
            raw_pdoa2s( 1 : end - 1, : ) = raw_pdoa2s( 2 : end, : );
            raw_pair_ranges( :, :, 1 : end - 1 ) = raw_pair_ranges( :, :, 2 : end );
            raw_ranges( end, : ) = ranges( : );
            raw_azims( end, : ) = azims( : );
%             raw_azims( end, : ) = from_pdoas_to_aoa( pdoa1s, pdoa2s );
            raw_pdoa1s( end, : ) = pdoa1s( : );
            raw_pdoa2s( end, : ) = pdoa2s( : );
            raw_pair_ranges( :, :, end ) = pair_ranges;
        end

        plot_cnt = 0;
        p = [];
        l = {};
        cla( ax2 );
        hold( ax2, 'on' );
        for i = 1 : NODE_NUM
            if numel( find( raw_ranges( :, i ) ~= 0 ) ) > 0
                raw_ranges( raw_ranges( :, i ) == 0, i ) = NaN;
                p( plot_cnt + 1 ) = plot( ax2, raw_ranges( :, i ) );
                l{ plot_cnt + 1 } = [ 'Ranges between self and ', num2str( i ) ];
                plot_cnt = plot_cnt + 1;
            end
        end
        legend( p, l );
        hold( ax2, 'off' );
%         raw_ranges( raw_ranges == 0 ) = NaN;
%         plot( ax2, raw_ranges );
%         ylim( ax2, [ 0, 6 ] );

        raw_azims( raw_azims == 0 ) = NaN;
        plot( ax3, raw_azims );
        ylim( ax3, [ -180, 180 ] );

        raw_pdoa1s( raw_pdoa1s == 0 ) = NaN;
        plot( ax4, raw_pdoa1s );
        ylim( ax4, [ -7000, 7000 ] );

        raw_pdoa2s( raw_pdoa2s == 0 ) = NaN;
        plot( ax5, raw_pdoa2s );
        ylim( ax5, [ -7000, 7000 ] );
        
        plot_cnt = 0;
        p = [];
        l = {};
        cla( ax6 );
        hold( ax6, 'on' );
        for i = 1 : NODE_NUM
            for j = 1 : NODE_NUM
                if j >= i
                    continue;
                end
                pair_range = raw_pair_ranges( i, j, : );
                pair_range = pair_range( : );
                if numel( find( pair_range > 0 ) ) > 0
                    pair_range( pair_range == 0 ) = NaN;
                    p( plot_cnt + 1 ) = plot( ax6, pair_range );
                    l{ plot_cnt + 1 } = [ 'Range between ', num2str( i ), ' and ', num2str( j ) ];
                    plot_cnt = plot_cnt + 1;
                end
            end
        end
        legend( p, l );
        hold( ax6, 'off' );

        pause( 0.1 );
    end
%     
%     fclose all;
%     delete( instrfindall );
%     
%     serial_inst = serial( SerialName );
%     set( serial_inst, 'BaudRate', BaudRate );
%     set( serial_inst, 'InputBufferSize', 1024 );
%     fopen( serial_inst );
end

function [ positions, ranges, azims, pdoa1s, pdoa2s ] = proc_raw_data( raw_data )

    MsgLen = 506;
    PairMeasIndex = 6;
    PairMeasLen = 26;
    PairMeasNum = 19;
    start_index = 0;
    for i = 1 : ( length( raw_data ) - MsgLen + 1 )
        if raw_data( i ) == hex2dec( 'aa' ) && raw_data( i + 1 ) == hex2dec( '55' ) && ...
           raw_data( i + 2 ) == hex2dec( 'a5' ) && raw_data( i + 3 ) == hex2dec( '5a' )
           start_index = i;
           break;
        end
    end
    
    distance_c = zeros( PairMeasNum + 1, 1 );
    aoa_c = zeros( PairMeasNum + 1, 1 );
    pdoa1_c = zeros( PairMeasNum + 1, 1 );
    pdoa2_c = zeros( PairMeasNum + 1, 1 );
    distance_r = zeros( PairMeasNum + 1, PairMeasNum + 1 );

    for i = PairMeasIndex : PairMeasLen : ( PairMeasIndex + PairMeasLen * ( PairMeasNum - 1 ) )
        devid = raw_data( start_index + i );
        if devid ~= 0
            distance_c( devid ) = ( raw_data( start_index + i + 18 ) + raw_data( start_index + i + 19 ) * 256 ) / 100;
            aoa_c( devid ) = ( raw_data( start_index + i + 20 ) + raw_data( start_index + i + 21 ) * 256 );
            if aoa_c( devid ) >= 32768
                aoa_c( devid ) = aoa_c( devid ) - 65536;
            end
            pdoa1_c( devid ) = ( raw_data( start_index + i + 22 ) + raw_data( start_index + i + 23 ) * 256 );
            if pdoa1_c( devid ) >= 32768
                pdoa1_c( devid ) = pdoa1_c( devid ) - 65536;
            end
            pdoa2_c( devid ) = ( raw_data( start_index + i + 24 ) + raw_data( start_index + i + 25 ) * 256 );
            if pdoa2_c( devid ) >= 32768
                pdoa2_c( devid ) = pdoa2_c( devid ) - 65536;
            end

            target_dev_id = raw_data( start_index + i + 2 );
            if target_dev_id ~= 0
                distance_r( target_dev_id, devid ) = raw_data( start_index + i + 3 ) + raw_data( start_index + i + 4 ) * 256;
                if distance_r( target_dev_id, devid ) >= 32768
                    distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) - 65536;
                end
                distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) / 100;
            end

            target_dev_id = raw_data( start_index + i + 5 );
            if target_dev_id ~= 0
                distance_r( target_dev_id, devid ) = raw_data( start_index + i + 6 ) + raw_data( start_index + i + 7 ) * 256;
                if distance_r( target_dev_id, devid ) >= 32768
                    distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) - 65536;
                end
                distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) / 100;
            end
        end
    end
    
    ranges = distance_c;
    azims = aoa_c;
    pdoa1s = pdoa1_c;
    pdoa2s = pdoa2_c;

    valid_devids = find( distance_c ~= 0 );
    distance_c = distance_c( valid_devids );
    distance_r = distance_r( valid_devids, valid_devids );
    aoa_c = aoa_c( valid_devids );
    for i = 1 : length( valid_devids )
        for j = i + 1 : length( valid_devids )
            if distance_r( i, j ) ~= 0 && distance_r( j, i ) ~= 0
                distance_r( i, j ) = ( distance_r( i, j ) + distance_r( j, i ) ) / 2;
                distance_r( j, i ) = distance_r( i, j );
            else
                distance_r( i, j ) = 0;
                distance_r( j, i ) = 0;
            end
        end
    end
    
    if numel( valid_devids ) >= 2

        positions_init = CentralizedSDPCL( valid_devids, distance_c', distance_r, 2, sdpsettings( 'solver', 'sdpt3' ) );
        positions = fminsearch( @( x ) non_convex_obj_func( x, distance_c', distance_r ), positions_init );
%         [ ~, positions ] = PnP2D( aoa_c / 180 * pi, positions( :, 2 : end ) );
%         positions = [ zeros( 2, 1 ), positions ];

    else
        
        positions = [];
        
    end
end

function [ positions, ranges, pair_ranges, azims, pdoa1s, pdoa2s, start_index ] = proc_raw_data_hua2( raw_data )

    MsgLen = 544;
    PairMeasIndex = 10;
    PairMeasLen = 28;
    PairMeasNum = 19;
    start_index = 0;
    for i = 1 : ( length( raw_data ) - MsgLen + 1 )
        if raw_data( i ) == hex2dec( 'eb' ) && raw_data( i + 1 ) == hex2dec( '90' ) && ...
           raw_data( i + 2 ) == hex2dec( '1c' ) && raw_data( i + 3 ) == hex2dec( '02' )
           start_index = i;
           break;
        end
    end
    
    if start_index == 0 || raw_data( start_index ) ~= hex2dec( 'eb' )
        positions = [];
        ranges = zeros( PairMeasNum + 1, 1 );
        pair_ranges = zeros( PairMeasNum + 1, PairMeasNum + 1 );
        azims = zeros( PairMeasNum + 1, 1 );
        pdoa1s = zeros( PairMeasNum + 1, 1 );
        pdoa2s = zeros( PairMeasNum + 1, 1 );
        return;
    end
    
    distance_c = zeros( PairMeasNum + 1, 1 );
    aoa_c = zeros( PairMeasNum + 1, 1 );
    pdoa1_c = zeros( PairMeasNum + 1, 1 );
    pdoa2_c = zeros( PairMeasNum + 1, 1 );
    distance_r = zeros( PairMeasNum + 1, PairMeasNum + 1 );

    for i = PairMeasIndex : PairMeasLen : ( PairMeasIndex + PairMeasLen * ( PairMeasNum - 1 ) )
        devid = raw_data( start_index + i );
        if devid <=  PairMeasNum + 1 && devid > 0
            distance_c( devid ) = ( raw_data( start_index + i + 18 ) + raw_data( start_index + i + 19 ) * 256 ) / 100;
            aoa_c( devid ) = ( raw_data( start_index + i + 20 ) + raw_data( start_index + i + 21 ) * 256 );
            if aoa_c( devid ) >= 32768
                aoa_c( devid ) = aoa_c( devid ) - 65536;
            end
            pdoa1_c( devid ) = ( raw_data( start_index + i + 22 ) + raw_data( start_index + i + 23 ) * 256 );
            if pdoa1_c( devid ) >= 32768
                pdoa1_c( devid ) = pdoa1_c( devid ) - 65536;
            end
            pdoa2_c( devid ) = ( raw_data( start_index + i + 24 ) + raw_data( start_index + i + 25 ) * 256 );
            if pdoa2_c( devid ) >= 32768
                pdoa2_c( devid ) = pdoa2_c( devid ) - 65536;
            end

            target_dev_id = raw_data( start_index + i + 2 );
            if target_dev_id ~= 0
                distance_r( target_dev_id, devid ) = raw_data( start_index + i + 3 ) + raw_data( start_index + i + 4 ) * 256;
                if distance_r( target_dev_id, devid ) >= 32768
                    distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) - 65536;
                end
                distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) / 100;
            end

            target_dev_id = raw_data( start_index + i + 5 );
            if target_dev_id ~= 0
                distance_r( target_dev_id, devid ) = raw_data( start_index + i + 6 ) + raw_data( start_index + i + 7 ) * 256;
                if distance_r( target_dev_id, devid ) >= 32768
                    distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) - 65536;
                end
                distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) / 100;
            end
            
            target_dev_id = raw_data( start_index + i + 8 );
            if target_dev_id ~= 0
                distance_r( target_dev_id, devid ) = raw_data( start_index + i + 9 ) + raw_data( start_index + i + 10 ) * 256;
                if distance_r( target_dev_id, devid ) >= 32768
                    distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) - 65536;
                end
                distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) / 100;
            end
            
            target_dev_id = raw_data( start_index + i + 11 );
            if target_dev_id ~= 0
                distance_r( target_dev_id, devid ) = raw_data( start_index + i + 12 ) + raw_data( start_index + i + 13 ) * 256;
                if distance_r( target_dev_id, devid ) >= 32768
                    distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) - 65536;
                end
                distance_r( target_dev_id, devid ) = distance_r( target_dev_id, devid ) / 100;
            end
        end
    end
    
    ranges = distance_c;
    distance_r( distance_r == 0 ) = NaN;
    pair_ranges = ( distance_r + distance_r' ) / 2;
    azims = aoa_c;
    pdoa1s = pdoa1_c;
    pdoa2s = pdoa2_c;
    positions = [];
 
%     valid_devids = find( distance_c ~= 0 );
%     if numel( valid_devids ) == 0
%         positions = [];
%         return;
%     end
%     
%     distance_c = distance_c( valid_devids );
%     distance_r = distance_r( valid_devids, valid_devids );
%     aoa_c = aoa_c( valid_devids );
%     for i = 1 : length( valid_devids )
%         for j = i + 1 : length( valid_devids )
%             if distance_r( i, j ) ~= 0 && distance_r( j, i ) ~= 0
%                 distance_r( i, j ) = ( distance_r( i, j ) + distance_r( j, i ) ) / 2;
%                 distance_r( j, i ) = distance_r( i, j );
%             else
%                 distance_r( i, j ) = 0;
%                 distance_r( j, i ) = 0;
%             end
%         end
%     end
%     
%     if numel( valid_devids ) >= 3
% 
%         positions_init = CentralizedSDPCL( valid_devids, distance_c', distance_r, 2, sdpsettings( 'solver', 'sdpt3' ) );
%         positions = fminsearch( @( x ) non_convex_obj_func( x, distance_c', distance_r ), positions_init );
%         [ ~, positions ] = PnP2D( aoa_c / 180 * pi, positions( :, 2 : end ) );
%         positions = [ zeros( 2, 1 ), positions ];
% 
%     elseif numel( valid_devids ) > 0
% %         disp( valid_devids );
%         positions = zeros( 2, numel( valid_devids ) + 1 );
%         for i = 1 : numel( valid_devids )
%             positions( :, i + 1 ) = [ distance_c( i ) * cos( aoa_c( i ) / 180 * pi ); distance_c( i ) * sin( aoa_c( i ) / 180 * pi ) ];
%         end
%         
%     end
end

function aoa = from_pdoas_to_aoa( pdoa1, pdoa2 )
    aoa = zeros( size( pdoa1 ) );
    idx = find( ( pdoa1 ~= 0 ) & ( pdoa2 ~= 0 ) );
    pdoa1 = pdoa1( idx );
    pdoa2 = pdoa2( idx );
    pdoa1r = pdoa1 / 6434 * pi;
    pdoa2r = pdoa2 / 6434 * pi;
    cos_elev_sin_azi = -0.477464 * pdoa1r;
    cos_elev_cos_azi = 0.275664 * pdoa1r -0.551328 * pdoa2r;
    aoa( idx ) = ( -atan2( cos_elev_sin_azi, cos_elev_cos_azi ) / pi * 180 ); 
end
