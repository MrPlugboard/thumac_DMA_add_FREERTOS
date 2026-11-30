function [ att, positions_rot ] = PnP2D( pdoa_map, positions )

    if numel( pdoa_map ) == 0 || numel( positions ) == 0
        att = 0;
        positions_rot = [];
        return;
    end
    
    if length( pdoa_map ) ~= size( positions, 2 )
        att = 0;
        positions_rot = positions;
        return;
    end
    
    bearings = atan2( positions( 2, : ), positions( 1, : ) )';
    cost_func = @( a ) sum( ( AttDiff2D( bearings - a - pdoa_map, 0 ) .^ 2 ) );
    [ att, min_cost, ~ ] = fminbnd( cost_func, -pi, pi );
    
    bearings = atan2( positions( 1, : ), positions( 2, : ) )';
    cost_func_mirror = @( a ) sum( ( AttDiff2D( bearings - a - pdoa_map, 0 ) .^ 2 ) );
    [ att_mirror, min_cost_mirror, ~ ] = fminbnd( cost_func_mirror, -pi, pi );
    
    if min_cost < min_cost_mirror

        rot_mat = [ [ cos( att ); sin( att ) ], [ -sin( att ); cos( att ) ] ];
        positions_rot = rot_mat.' * positions;
        att = att;
        
    else
       
        rot_mat = [ [ cos( att_mirror ); sin( att_mirror ) ], [ -sin( att_mirror ); cos( att_mirror ) ] ];
        positions_rot = rot_mat.' * [ positions( 2, : ); positions( 1, : ) ];
        att = att_mirror;
        
    end
end