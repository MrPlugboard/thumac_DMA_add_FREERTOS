clear all;
clc;
close all;

delete( instrfindall );
SerialName = 'COM15';
BaudRate = 115200;
ReadLen = 1560;

serial_inst = serial( SerialName );
set( serial_inst, 'BaudRate', BaudRate );
set( serial_inst, 'InputBufferSize', 2048 );
fopen( serial_inst );

figure1 = figure( 1 );
ax1 = axes( figure1 );

aoas_fifo = zeros( 19, 100 );
aoas_fifo_cnt = 0;
figure2 = figure( 2 );
ax2 = axes( figure2 );

dists_fifo = zeros( 190, 100 );
dists_fifo_cnt = 0;
figure3 = figure( 3 );
ax3 = axes( figure3 );

while 1
    raw_data = fread( serial_inst, ReadLen, 'uint8' );
    if numel( raw_data ) ~= ReadLen
        continue;
    end

    [ self_id, idxs, positions, aoas_mat, raw_dists_mat ] = do_proc_local_dists_and_self_aoas_msg( raw_data );
%     if self_id ~= 0 && numel( idxs ) > 0 && size( positions, 1 ) == numel( idxs )
%         cla( ax1 );
%         plot( ax1, positions, 'r*' );
%     end
    
    if aoas_fifo_cnt < 100
        aoas_fifo( :, aoas_fifo_cnt + 1 ) = aoas_mat;
        aoas_fifo_cnt = aoas_fifo_cnt + 1;
    else
        aoas_fifo( :, 1 : 99 ) = aoas_fifo( :, 2 : 100 );
        aoas_fifo( :, 100 ) = aoas_mat;
    end
    aoas_fifo( aoas_fifo == 0 ) = NaN;
    cla( ax2 );
    plot( ax2, aoas_fifo' );

    if dists_fifo_cnt < 100
        dists_fifo( :, dists_fifo_cnt + 1 ) = raw_dists_mat;
        dists_fifo_cnt = dists_fifo_cnt + 1;
    else
        dists_fifo( :, 1 : 99 ) = dists_fifo( :, 2 : 100 );
        dists_fifo( :, 100 ) = raw_dists_mat;
    end
    dists_fifo( dists_fifo == 0 ) = NaN;
    cla( ax3 );
    plot( ax3, dists_fifo' );
    
    pause( 0.1 );
end

function [ self_id, idxs, positions, aoas_mat, raw_dists_mat ] = do_proc_local_dists_and_self_aoas_msg( raw_data )
    MsgLen = 430;
    start_index = 0;
    for i = 1 : ( length( raw_data ) - MsgLen + 1 )
        if raw_data( i ) == hex2dec( 'eb' ) && raw_data( i + 1 ) == hex2dec( '90' ) && ...
            raw_data( i + 2 ) == hex2dec( 'aa' ) && raw_data( i + 3 ) == hex2dec( '01' ) && ...
            mod( sum( raw_data( i + 2 : i + 428 ) ), 256 ) == raw_data( i + 429 )
            start_index = i;
            break;
        end
    end

    if start_index ~= 0
        NodeCnt = 20;
        self_id = raw_data( i + 4 );

        dists_mat = zeros( NodeCnt, NodeCnt );
        raw_dists_mat = zeros( NodeCnt * ( NodeCnt - 1 ) / 2, 1 );
        dist_read_cnt = 0;
        for i = 1 : NodeCnt
            for j = 1 : NodeCnt
                if i > j
                    dists_mat( i, j ) = raw_data( start_index + 8 + 2 * dist_read_cnt ) + raw_data( start_index + 9 + 2 * dist_read_cnt ) * 256;
                    dists_mat( i, j ) = dists_mat( i, j ) / 100;
                    dists_mat( j, i ) = dists_mat( i, j );
                    dist_read_cnt = dist_read_cnt + 1;

                    raw_dists_mat( dist_read_cnt ) = dists_mat( i, j );
                end
            end
        end

        aoas_mat = zeros( NodeCnt - 1, 1 );
        aoa_read_cnt = 0;
        for i = 1 : NodeCnt - 1
            aoas_mat( i ) = raw_data( start_index + 8 + 2 * dist_read_cnt + 2 * aoa_read_cnt ) + raw_data( start_index + 8 + 2 * dist_read_cnt + 2 * aoa_read_cnt + 1 ) * 256;
            if aoas_mat( i ) >= 32768
                aoas_mat( i ) = aoas_mat( i ) - 65536;
            end
            aoa_read_cnt = aoa_read_cnt + 1;
        end
        
%         [ idxs, positions ] = get_positions_from_dists( dists_mat, 0.3, 0.3 );
        idxs = [];
        positions = [];
    else
        self_id = 0;
        idxs = [];
        positions = [];
        aoas_mat = [];
    end
end