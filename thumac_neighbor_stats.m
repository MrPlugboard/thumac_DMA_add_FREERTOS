function summary = thumac_neighbor_stats(uwb)
%THUMAC_NEIGHBOR_STATS Summarize reception, range and angle in checksum-verified UWB reports.
% A peer is online only if it appears in the last valid UWB report.
% Distances are centimeters on the wire. AoA is signed degrees on the wire.

    summary = struct('online_count', 0, 'seen_count', 0, ...
        'latest_device_id', [], 'raw_angle_min_deg', [], ...
        'raw_angle_max_deg', [], 'peers', struct([]));
    if isempty(uwb), return; end

    summary.latest_device_id = double(uwb(end).dev_id);
    capacity = numel(uwb) * numel(uwb(1).pair_meass);
    keys = zeros(capacity, 2);
    distances = zeros(capacity, 1);
    angles = zeros(capacity, 1);
    frameNumbers = zeros(capacity, 1);
    sampleCount = 0;
    for frameIndex = 1:numel(uwb)
        pairs = uwb(frameIndex).pair_meass;
        for pairIndex = 1:numel(pairs)
            pair = pairs(pairIndex);
            if pair.dev_id == 0, continue; end
            sampleCount = sampleCount + 1;
            keys(sampleCount, :) = [double(pair.swarm_id), double(pair.dev_id)];
            distances(sampleCount) = NaN;
            if pair.dist ~= 0
                distances(sampleCount) = double(pair.dist) / 100;
            end
            angles(sampleCount) = NaN;
            if bitget(pair.los_flag, 8)
                angleValid = bitget(pair.los_flag, 1);
            else
                angleValid = pair.aoa ~= 0 || pair.pdoa1 ~= 0 || pair.pdoa2 ~= 0;
            end
            if angleValid, angles(sampleCount) = double(pair.aoa); end
            frameNumbers(sampleCount) = frameIndex;
        end
    end
    if sampleCount == 0, return; end
    keys = keys(1:sampleCount, :);
    distances = distances(1:sampleCount);
    angles = angles(1:sampleCount);
    frameNumbers = frameNumbers(1:sampleCount);

    validAngles = angles(~isnan(angles));
    summary.raw_angle_min_deg = min(validAngles);
    summary.raw_angle_max_deg = max(validAngles);
    peerKeys = unique(keys, 'rows');
    emptyPeer = struct('swarm_id', 0, 'dev_id', 0, 'online', false, ...
        'sample_count', 0, 'report_presence_percent', 0, ...
        'range_count', 0, 'angle_count', 0, ...
        'range_report_percent', 0, 'angle_report_percent', 0, ...
        'last_seen_frame', 0, 'last_seen_age_frames', 0, ...
        'latest_distance_m', NaN, 'latest_angle_deg', NaN, ...
        'distance_mean_m', NaN, 'distance_std_m', NaN, ...
        'distance_min_m', NaN, 'distance_max_m', NaN, ...
        'distance_p10_m', NaN, 'distance_median_m', NaN, ...
        'distance_p90_m', NaN, 'angle_mean_deg', NaN, ...
        'angle_std_deg', NaN, 'angle_p10_offset_deg', NaN, ...
        'angle_p90_offset_deg', NaN, 'angle_resultant_length', NaN, ...
        'distance_samples_m', [], 'angle_samples_deg', []);
    peers = repmat(emptyPeer, size(peerKeys, 1), 1);
    for k = 1:size(peerKeys, 1)
        selected = keys(:, 1) == peerKeys(k, 1) & ...
            keys(:, 2) == peerKeys(k, 2);
        d = distances(selected);
        d = d(~isnan(d));
        a = angles(selected);
        a = a(~isnan(a));
        frames = frameNumbers(selected);
        radians = deg2rad(a);
        meanAngle = atan2(mean(sin(radians)), mean(cos(radians))) * 180 / pi;
        meanAngle = wrap_degrees(meanAngle);
        residuals = wrap_degrees(a - meanAngle);

        peers(k).swarm_id = peerKeys(k, 1);
        peers(k).dev_id = peerKeys(k, 2);
        peers(k).online = frames(end) == numel(uwb);
        peers(k).sample_count = numel(frames);
        peers(k).range_count = numel(d);
        peers(k).angle_count = numel(a);
        peers(k).range_report_percent = 100 * numel(d) / numel(uwb);
        peers(k).angle_report_percent = 100 * numel(a) / numel(uwb);
        peers(k).report_presence_percent = 100 * numel(unique(frames)) / numel(uwb);
        peers(k).last_seen_frame = frames(end);
        peers(k).last_seen_age_frames = numel(uwb) - frames(end);
        if ~isempty(d), peers(k).latest_distance_m = d(end); end
        if ~isempty(a), peers(k).latest_angle_deg = wrap_degrees(a(end)); end
        peers(k).distance_mean_m = mean(d);
        peers(k).distance_std_m = sample_std(d);
        if ~isempty(d)
            peers(k).distance_min_m = min(d);
            peers(k).distance_max_m = max(d);
        end
        peers(k).distance_p10_m = percentile(d, 10);
        peers(k).distance_median_m = percentile(d, 50);
        peers(k).distance_p90_m = percentile(d, 90);
        peers(k).angle_mean_deg = meanAngle;
        peers(k).angle_std_deg = sample_std(residuals);
        peers(k).angle_p10_offset_deg = percentile(residuals, 10);
        peers(k).angle_p90_offset_deg = percentile(residuals, 90);
        peers(k).angle_resultant_length = hypot(mean(cos(radians)), ...
            mean(sin(radians)));
        peers(k).distance_samples_m = d;
        peers(k).angle_samples_deg = a;
    end
    summary.peers = peers;
    summary.seen_count = numel(peers);
    summary.online_count = sum([peers.online]);
end

function value = wrap_degrees(angle)
    value = mod(angle + 180, 360) - 180;
end

function value = sample_std(values)
    if isempty(values), value = NaN;
    elseif numel(values) == 1, value = 0;
    else, value = std(values, 0); end
end

function value = percentile(values, percent)
    if isempty(values), value = NaN; return; end
    sorted = sort(values(:));
    index = 1 + (numel(sorted) - 1) * percent / 100;
    low = floor(index);
    high = ceil(index);
    value = sorted(low) + (index - low) * (sorted(high) - sorted(low));
end
