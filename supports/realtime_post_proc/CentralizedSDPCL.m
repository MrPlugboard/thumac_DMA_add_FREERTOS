function positions = CentralizedSDPCL( devIDs, distances_c, distances_r, dim, ops )

    assert( dim == 2 || dim == 3 );
    assert( length( devIDs ) == length( distances_c ) && length( distances_r ) == length( distances_c ) );
    positions = zeros( dim, length( devIDs ) );
    
    eleNums = length( devIDs ) + 1;
    
    Z = sdpvar( eleNums, eleNums );
    
    f = 0;
    
    for i = 1 : length( devIDs )
        g = zeros( eleNums, 1 );
        g( 1 ) = 1;
        g( i + 1 ) = -1;
        f = f + ( g' * Z * g - distances_c( i ).^2 ) ^ 2;
    end
    
    for i = 1 : length( devIDs )
        for j = i : length( devIDs )
            if distances_r( i, j ) ~= 0
                g = zeros( eleNums, 1 );
                g( i + 1 ) = 1;
                g( j + 1 ) = -1;
                f = f + 1 * ( g' * Z * g - distances_r( i, j ).^2 ) ^ 2;
            end
        end
    end
    
    e = [ 1; zeros( eleNums - 1, 1 ) ];
    c = [ Z >= 0 ] + [ Z( 1, : ) == 0 ] + [ Z( :, 1 ) == 0 ];
    
    s = solvesdp( c, f, ops );
    
    [ eigV, eigD ] = eig( value( Z ) );
    positions = eigV( :, end - dim + 1 : end );
    for i = 1 : dim
        positions( :, i ) = positions( :, i ) * sqrt( eigD( end - dim + i, end - dim + i ) );
    end
    positions = positions.';
    
end