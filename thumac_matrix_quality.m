function quality = thumac_matrix_quality(frames, expectedIds, expectedCount)
%THUMAC_MATRIX_QUALITY Measure directed timestamp coverage in valid UART frames.

    quality = struct([]);
    if isempty(frames), return; end

    n = double(frames(1).slot_count);
    observer = double(frames(1).dev_id);
    role = frames(1).role;
    group = frames(1).group_id;
    if any([frames.slot_count] ~= n | [frames.dev_id] ~= observer | ...
            [frames.role] ~= role | [frames.group_id] ~= group)
        error('THUMAC:MatrixSource', 'Analyze one observer, group and slot configuration per capture.');
    end
    self = [];
    if role == 1, self = observer; end
    expectedIds = expectedIds(:).';
    if ~isempty(expectedIds)
        validateattributes(expectedIds, {'numeric'}, ...
            {'vector', 'integer', 'positive', '<=', n}, mfilename, 'expectedIds');
    end
    if numel(unique(expectedIds)) ~= numel(expectedIds)
        error('THUMAC:MatrixNodes', 'Expected node IDs must be unique.');
    end

    frameCount = numel(frames);
    seen = false(1, n);
    rx = false(frameCount, n);
    rowObserved = false(frameCount, n);
    tx = false(frameCount, n);
    links = false(n, n, frameCount);
    for k = 1:frameCount
        entries = frames(k).stamps ~= 0;
        rx(k, :) = frames(k).local_rx(:).' ~= 0;
        tx(k, :) = diag(entries).';
        rowObserved(k, :) = tx(k, :);
        % Our own row is recorded locally, even when our TX slot was skipped.
        rowObserved(k, self) = true;
        links(:, :, k) = entries & rowObserved(k, :).';
        seen = seen | rx(k, :) | any(entries, 1) | any(entries, 2).';
    end
    observedIds = union(find(seen), self);
    if isempty(expectedIds)
        ids = observedIds;
        expectedSelection = numel(ids) == expectedCount;
    else
        ids = union(expectedIds, self);
        expectedSelection = numel(ids) == expectedCount && ...
            isempty(setdiff(observedIds, ids));
    end
    peers = setdiff(ids, self);
    linkMask = ~eye(numel(ids));
    linkCounts = sum(links(ids, ids, :), 3);
    rowCounts = sum(rowObserved(:, ids), 1);
    conditional = 100 * linkCounts ./ rowCounts.';
    conditional(~linkMask) = NaN;
    coverage = 100 * linkCounts / frameCount;
    coverage(~linkMask) = NaN;

    complete = all(rx(:, peers), 2) & all(tx(:, ids), 2);
    if numel(ids) > 1
        for k = 1:frameCount
            entries = links(ids, ids, k);
            complete(k) = complete(k) && all(entries(linkMask));
        end
    end
    quality = struct('observer_id', observer, 'group_id', group, ...
        'expected_count', expectedCount, 'observed_ids', observedIds, ...
        'node_ids', ids, 'peer_ids', peers, 'frame_count', frameCount, ...
        'local_rx_count', sum(rx(:, peers), 1), ...
        'local_rx_percent', 100 * sum(rx(:, peers), 1) / frameCount, ...
        'row_observed_count', rowCounts, 'link_count', linkCounts, ...
        'link_when_observed_percent', conditional, ...
        'link_all_frames_percent', coverage, ...
        'local_tx_count', sum(tx(:, self), 1), ...
        'complete_frame_count', nnz(complete), ...
        'expected_nodes_observed', expectedSelection && all(ismember(ids, observedIds)), ...
        'all_sampled_frames_complete', expectedSelection && all(complete));
end
