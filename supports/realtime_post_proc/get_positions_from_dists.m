% dists is a struct with idx1, idx2 and range, to make use of matlab's parallel proc.
% dists can also be a matrix.
function [ idxs, positions ] = get_positions_from_dists( dists_mat, residual_th, edge_th )
    assert( size( dists_mat, 1 ) == size( dists_mat, 2 ) );

    node_count = size( dists_mat, 1 );

    triangle_dists_struct.idx1 = zeros( 3, 1 );
    triangle_dists_struct.idx2 = zeros( 3, 1 );
    triangle_dists_struct.range = zeros( 3, 1 );

    added_node_set.idx = zeros( node_count, 1 );
    added_node_set.position = zeros( node_count, 2 );

    total_edge_set.idx1 = zeros( node_count * ( node_count - 1 ) / 2, 1 );
    total_edge_set.idx2 = zeros( node_count * ( node_count - 1 ) / 2, 1 );
    total_edge_set.range = zeros( node_count * ( node_count - 1 ) / 2, 1 );

    max_total_edge_count = 0;
    max_total_node_count = 0;
    max_total_edge_set = total_edge_set;
    max_total_node_set = added_node_set;

    for idx1 = 1 : node_count
        for idx2 = idx1 + 1 : node_count
            for idx3 = idx2 + 1 : node_count

                added_node_count = 0;
                total_edge_count = 0;

                if dists_mat( idx2, idx1 ) == 0
                    continue;
                else
                    triangle_dists_struct.idx1( 1 ) = idx2;
                    triangle_dists_struct.idx2( 1 ) = idx1;
                    triangle_dists_struct.range( 1 ) = dists_mat( idx2, idx1 );
                end
                if dists_mat( idx3, idx1 ) == 0
                    continue;
                else
                    triangle_dists_struct.idx1( 2 ) = idx3;
                    triangle_dists_struct.idx2( 2 ) = idx1;
                    triangle_dists_struct.range( 2 ) = dists_mat( idx3, idx1 );
                end
                if dists_mat( idx3, idx2 ) == 0
                    continue;
                else
                    triangle_dists_struct.idx1( 3 ) = idx3;
                    triangle_dists_struct.idx2( 3 ) = idx2;
                    triangle_dists_struct.range( 3 ) = dists_mat( idx3, idx2 );
                end

                [ triangle_idxs, triangle_positions, triangle_valid ] = get_positions_from_triangle( triangle_dists_struct );
                if triangle_valid == 0
                    continue;
                end

                total_edge_count = total_edge_count + 1;
                total_edge_set.idx1( total_edge_count ) = triangle_dists_struct.idx1( 1 );
                total_edge_set.idx2( total_edge_count ) = triangle_dists_struct.idx2( 1 );
                total_edge_set.range( total_edge_count ) = triangle_dists_struct.range( 1 );

                total_edge_count = total_edge_count + 1;
                total_edge_set.idx1( total_edge_count ) = triangle_dists_struct.idx1( 2 );
                total_edge_set.idx2( total_edge_count ) = triangle_dists_struct.idx2( 2 );
                total_edge_set.range( total_edge_count ) = triangle_dists_struct.range( 2 );

                total_edge_count = total_edge_count + 1;
                total_edge_set.idx1( total_edge_count ) = triangle_dists_struct.idx1( 3 );
                total_edge_set.idx2( total_edge_count ) = triangle_dists_struct.idx2( 3 );
                total_edge_set.range( total_edge_count ) = triangle_dists_struct.range( 3 );

                for idx4 = 1 : node_count
                    if idx1 == idx4 || idx2 == idx4 || idx3 == idx4
                        continue;
                    end

                    tag_anchor_range = zeros( 3, 1 );
                    if dists_mat( triangle_idxs( 1 ), idx4 ) == 0
                        continue;
                    else
                        tag_anchor_range( 1 ) = dists_mat( triangle_idxs( 1 ), idx4 );
                    end
                    if dists_mat( triangle_idxs( 2 ), idx4 ) == 0
                        continue;
                    else
                        tag_anchor_range( 2 ) = dists_mat( triangle_idxs( 2 ), idx4 );
                    end
                    if dists_mat( triangle_idxs( 3 ), idx4 ) == 0
                        continue;
                    else
                        tag_anchor_range( 3 ) = dists_mat( triangle_idxs( 3 ), idx4 );
                    end

                    [ tag_position, tag_residuals ] = get_position_from_anchors( triangle_positions, tag_anchor_range );
                    if max( abs( tag_residuals ) ) <= residual_th
                        
                        total_edge_count = total_edge_count + 1;
                        total_edge_set.idx1( total_edge_count ) = max( idx4, triangle_idxs( 1 ) );
                        total_edge_set.idx2( total_edge_count ) = min( idx4, triangle_idxs( 1 ) );
                        total_edge_set.range( total_edge_count ) = tag_anchor_range( 1 );

                        total_edge_count = total_edge_count + 1;
                        total_edge_set.idx1( total_edge_count ) = max( idx4, triangle_idxs( 2 ) );
                        total_edge_set.idx2( total_edge_count ) = min( idx4, triangle_idxs( 2 ) );
                        total_edge_set.range( total_edge_count ) = tag_anchor_range( 2 );

                        total_edge_count = total_edge_count + 1;
                        total_edge_set.idx1( total_edge_count ) = max( idx4, triangle_idxs( 3 ) );
                        total_edge_set.idx2( total_edge_count ) = min( idx4, triangle_idxs( 3 ) );
                        total_edge_set.range( total_edge_count ) = tag_anchor_range( 3 );

                        for i = 1 : added_node_count
                            idx5 = added_node_set.idx( i );
                            if dists_mat( idx4, idx5 ) ~= 0
                                if abs( norm( tag_position - added_node_set.position( i, : ) ) - dists_mat( idx4, idx5 ) ) <= edge_th
                                    total_edge_count = total_edge_count + 1;
                                    total_edge_set.idx1( total_edge_count ) = max( idx4, idx5 );
                                    total_edge_set.idx2( total_edge_count ) = min( idx4, idx5 );
                                    total_edge_set.range( total_edge_count ) = dists_mat( idx4, idx5 );
                                end
                            end
                        end

                        added_node_count = added_node_count + 1;
                        added_node_set.idx( added_node_count ) = idx4;
                        added_node_set.position( added_node_count, : ) = tag_position;
                    end
                end

                if total_edge_count > max_total_edge_count
                    max_total_edge_set = total_edge_set;
                    max_total_edge_count = total_edge_count;
                    
                    max_total_node_set.idx = max_total_node_set.idx * 0;
                    max_total_node_set.position = max_total_node_set.position * 0;
                    max_total_node_set.idx( 1 : added_node_count ) = added_node_set.idx( 1 : added_node_count );
                    max_total_node_set.position( 1 : added_node_count, : ) = added_node_set.position( 1 : added_node_count, : );
                    max_total_node_set.idx( added_node_count + 1 ) = triangle_idxs( 1 );
                    max_total_node_set.position( added_node_count + 1, : ) = triangle_positions( 1, : );
                    max_total_node_set.idx( added_node_count + 2 ) = triangle_idxs( 2 );
                    max_total_node_set.position( added_node_count + 2, : ) = triangle_positions( 2, : );
                    max_total_node_set.idx( added_node_count + 3 ) = triangle_idxs( 3 );
                    max_total_node_set.position( added_node_count + 3, : ) = triangle_positions( 3, : );
                    max_total_node_count = added_node_count + 3;
                end
            end
        end
    end

    positions = max_total_node_set.position( 1 : max_total_node_count, : );
    idxs = max_total_node_set.idx( 1 : max_total_node_count );
    positions = fminsearch( @( p ) dist_obj_func( p, idxs, max_total_edge_set, max_total_edge_count ), positions );
end

function [ idxs, positions, valid ] = get_positions_from_triangle( dists )
    assert( isstruct( dists ) );

    idxs = zeros( 3, 1 );
    positions = zeros( 3, 2 );

    [ dists.range, sort_idxs ] = sort( dists.range, 'descend' );
    dists.idx1 = dists.idx1( sort_idxs );
    dists.idx2 = dists.idx2( sort_idxs );

    idxs( 1 ) = dists.idx1( 1 );
    idxs( 2 ) = dists.idx2( 1 );
    positions( 1, : ) = [ 0, 0 ];
    positions( 2, : ) = [ dists.range( 1 ), 0 ];

    % The 3rd node id.
    
    if dists.idx1( 2 ) ~= idxs( 1 ) && dists.idx1( 2 ) ~= idxs( 2 )
        idxs( 3 ) = dists.idx1( 2 );
    else
        idxs( 3 ) = dists.idx2( 2 );
    end

    if dists.idx1( 2 ) == idxs( 1 ) || dists.idx2( 2 ) == idxs( 1 )
        positions( 3, 1 ) = ( dists.range( 2 ) ^ 2 - dists.range( 3 ) ^ 2 + dists.range( 1 ) ^ 2 ) / 2 / dists.range( 1 );
        positions( 3, 2 ) = sqrt( dists.range( 2 ) ^ 2 - positions( 3, 1 ) ^ 2 );
    else
        positions( 3, 1 ) = dists.range( 1 ) - ( dists.range( 2 ) ^ 2 - dists.range( 3 ) ^ 2 + dists.range( 1 ) ^ 2 ) / 2 / dists.range( 1 );
        positions( 3, 2 ) = sqrt( dists.range( 3 ) ^ 2 - positions( 3, 1 ) ^ 2 );
    end

    if positions( 3, 1 ) > 0 && positions( 3, 1 ) < dists.range( 1 ) && positions( 3, 2 ) > 0
        valid = 1;
    else
        valid = 0;
    end

end

function [ position, residuals ] = get_position_from_anchors( positions, ranges )
    assert( size( positions, 1 ) == numel( ranges ) );
    
    position = mean( positions );

    for i = 1 : 10
        relative_positions = positions - ones( numel( ranges ), 1 ) * position;
        predict_ranges = sqrt( sum( relative_positions .^ 2, 2 ) );
        relative_bearings = relative_positions ./ ( predict_ranges * ones( 1, 2 ) );
        residuals = ranges - predict_ranges;
        position = position - transpose( relative_bearings \ residuals );
    end
    
end

function cost = dist_obj_func( positions, idxs, edges, edge_count )
    cost = 0;
    for i = 1 : edge_count
        idx1 = edges.idx1( i );
        idx2 = edges.idx2( i );
        
        idx1 = find( idxs == idx1 );
        idx2 = find( idxs == idx2 );

        if numel( idx1 ) == 1 && numel( idx2 ) == 1
            cost = cost + abs( edges.range( i ) - norm( positions( idx1, : ) - positions( idx2, : ) ) );
        end
    end
end