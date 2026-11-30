function cost = non_convex_obj_func( positions, distances_c, distances_r )

    assert( ( size( positions, 2 ) - 1 ) == size( distances_c, 2 ) );
    assert( size( distances_r, 2 ) == size( distances_c, 2 ) );
    
    cost = 0;
    
    for i = 1 : size( distances_c, 2 )
        cost = cost + ( norm( positions( :, 1 ) - positions( :, i + 1 ) ) - distances_c( i ) ) ^ 2;
    end
    
    for i = 1 : size( distances_r, 1 )
        for j = 1 : size( distances_r, 2 )
            
            if distances_r( i, j ) ~= 0
                cost = cost + ( norm( positions( :, i + 1 ) - positions( :, j + 1 ) ) - distances_r( i, j ) ) ^ 2;
            end
            
        end
    end

end