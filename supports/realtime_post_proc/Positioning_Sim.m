clear all;
clc;
close all;

NODE_COUNT = 9;
POSITION_STD = 6;
DIST_STD = 0.1;

node_positions = randn( NODE_COUNT, 2 ) * POSITION_STD;
dists_mat = zeros( NODE_COUNT, NODE_COUNT );
for idx1 = 1 : NODE_COUNT
    for idx2 = 1 : NODE_COUNT
        if idx1 < idx2
            dists_mat( idx1, idx2 ) = norm( node_positions( idx1, : ) - node_positions( idx2, : ) ) + randn * DIST_STD;
            dists_mat( idx2, idx1 ) = dists_mat( idx1, idx2 );
        end
    end
end

dists_mat( 2, 1 ) = dists_mat( 2, 1 ) + 100;
dists_mat( 1, 2 ) = dists_mat( 1, 2 ) + 100;

tic
[ est_node_idxs, est_node_positions ] = get_positions_from_dists( dists_mat, 0.3, 0.3 );
toc

actual_node_positions = node_positions( est_node_idxs, : );

actual_node_positions = actual_node_positions - ones( size( actual_node_positions, 1 ), 1 ) * mean( actual_node_positions );
est_node_positions = est_node_positions - ones( size( est_node_positions, 1 ), 1 ) * mean( est_node_positions );

[ svd_u, ~, svd_v ] = svd( ( transpose( est_node_positions ) * actual_node_positions ) );
est_node_positions = transpose( svd_v * transpose( svd_u ) * transpose( est_node_positions ) );

figure( 1 );
hold on;
plot( actual_node_positions, 'r*' );
plot( est_node_positions, 'bo' );
hold off;