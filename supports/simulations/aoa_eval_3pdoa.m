clear all;
clc;
close all;

ANT_D = 1 / 3;
PDOA_STD_DEG = 3;
ITER = 1e4;

pos_r = [ ANT_D / 2 / sqrt( 3 ); ANT_D / 2; 0 ];
pos_1 = [ ANT_D / 2 / sqrt( 3 ); -ANT_D / 2; 0 ];
pos_2 = [ -ANT_D / sqrt( 3 ); 0; 0 ];

elev_deg_span = 10 : 5 : 80;
azim_deg_span = -180 : 5 : 180;

doa_err_map = zeros( length( elev_deg_span ), length( azim_deg_span ) );

for elev_deg_i = 1 : length( elev_deg_span )
    for azim_deg_i = 1 : length( azim_deg_span )
        
        est_err = zeros( ITER, 3 );
        for round = 1 : ITER
            elev_rad = elev_deg_span( elev_deg_i ) / 180 * pi;
            azim_rad = azim_deg_span( azim_deg_i ) / 180 * pi;
            elev_deg = elev_deg_span( elev_deg_i );
            azim_deg = azim_deg_span( azim_deg_i );
            doa = [ cos( elev_rad ) * cos( azim_rad ); cos( elev_rad ) * sin( azim_rad ); sin( elev_rad ) ];
            pdoa_1r_rad = ( ( pos_1 - pos_r )' * doa ) * 2 * pi + randn * PDOA_STD_DEG / 180 * pi;
            pdoa_2r_rad = ( ( pos_2 - pos_r )' * doa ) * 2 * pi + randn * PDOA_STD_DEG / 180 * pi;
            pdoa_12_rad = ( ( pos_1 - pos_2 )' * doa ) * 2 * pi + randn * PDOA_STD_DEG / 180 * pi;
            
            [ est_elev_deg, est_azim_deg ] = pdoa2aoa( pdoa_1r_rad, pdoa_2r_rad, pdoa_12_rad );
            est_elev_rad = est_elev_deg / 180 * pi;
            est_azim_rad = est_azim_deg / 180 * pi;
            est_doa = [ cos( est_elev_rad ) * cos( est_azim_rad ); cos( est_elev_rad ) * sin( est_azim_rad ); sin( est_elev_rad ) ];
            est_err( round, 1 : 3 ) = [ degree_sub( elev_deg, est_elev_deg ), degree_sub( azim_deg, est_azim_deg ), acos( ( 2 - norm( est_doa - doa ) ^ 2 ) / 2 ) / pi * 180 ];
        end
        disp( [ elev_deg, azim_deg, sqrt( mean(est_err( :, 1 ).^2) ), sqrt( mean(est_err( :, 2 ).^2) ), sqrt( mean(est_err( :, 3 ).^2) ) ] );
        doa_err_map( elev_deg_i, azim_deg_i ) = sqrt( mean(est_err( :, 3 ).^2) );
        
    end
end

figure1 = figure( 1 );
mesh( azim_deg_span, elev_deg_span, doa_err_map );

function [ elev_deg, azim_deg ] = pdoa2aoa( pdoa1r_rad, pdoa2r_rad, pdoa12_rad )
    if pdoa1r_rad > pi
        pdoa1r_rad = pdoa1r_rad - 2 * pi;
    end
    if pdoa1r_rad < -pi
        pdoa1r_rad = pdoa1r_rad + 2 * pi;
    end
    if pdoa2r_rad > pi
        pdoa2r_rad = pdoa2r_rad - 2 * pi;
    end
    if pdoa2r_rad < -pi
        pdoa2r_rad = pdoa2r_rad + 2 * pi;
    end
    if pdoa12_rad > pi
        pdoa12_rad = pdoa12_rad - 2 * pi;
    end
    if pdoa12_rad < -pi
        pdoa12_rad = pdoa12_rad + 2 * pi;
    end
    
    mat = [ -2 * pi / 3, 0; -pi / 3, -pi / sqrt( 3 ); pi / 3, -pi / sqrt( 3 ) ];
    y = [ pdoa1r_rad; pdoa2r_rad; -pdoa12_rad ];
    x = ( mat' * mat ) \ mat' * y;
    
    azim_deg = atan2( x( 1 ), x( 2 ) ) / pi * 180;
    elev_deg = acos( sqrt( sum( x.^2 ) ) ) / pi * 180;
    if imag( elev_deg ) ~= 0
        elev_deg = 0;
    end
end

function res = degree_sub( a, b )
    res = a - b;
    while res > 180
        res = res - 360;
    end
    while res < -180
        res = res + 360;
    end
end