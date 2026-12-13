function figureHandle = thumac_plot_neighbors(summary, outputFile)
%THUMAC_PLOT_NEIGHBORS Show samples, P10-P90, mean and sample standard deviation.
% Angle samples are unwrapped around each peer's circular mean for display.

    peers = summary.peers;
    figureHeight = max(800, 45 * numel(peers) + 300);
    figureHandle = figure('Name', 'THUMAC neighbor quality', ...
        'NumberTitle', 'off', 'Color', 'w', ...
        'Position', [80, 80, 1350, figureHeight]);
    if isempty(peers)
        axes('Position', [0.08, 0.08, 0.84, 0.84]);
        axis off;
        text(0.5, 0.55, 'No valid neighbor measurements in this capture', ...
            'Units', 'normalized', 'HorizontalAlignment', 'center', ...
            'FontSize', 16);
        text(0.5, 0.45, 'No peer IDs were reported', ...
            'Units', 'normalized', 'HorizontalAlignment', 'center');
    else
        labels = cell(numel(peers), 1);
        showSwarm = any([peers.swarm_id] ~= 0);
        for k = 1:numel(peers)
            if peers(k).online, state = 'online';
            else, state = 'seen earlier'; end
            if showSwarm
                labels{k} = sprintf('swarm %d / ID %d (%s)', ...
                    peers(k).swarm_id, peers(k).dev_id, state);
            else
                labels{k} = sprintf('ID %d (%s)', peers(k).dev_id, state);
            end
        end
        distanceAxes = axes('Position', [0.22, 0.56, 0.48, 0.36]);
        draw_panel(distanceAxes, peers, labels, false);
        angleAxes = axes('Position', [0.22, 0.10, 0.48, 0.36]);
        draw_panel(angleAxes, peers, labels, true);
        annotation(figureHandle, 'textbox', [0.72, 0.47, 0.26, 0.06], ...
            'String', 'Dots: samples   pale line: P10-P90   dark line: mean +/- sample SD', ...
            'FitBoxToText', 'off', 'EdgeColor', 'none', 'FontSize', 10);
    end
    if isempty(summary.latest_device_id)
        selfLabel = 'self ID unknown';
    else
        selfLabel = sprintf('self ID %d', summary.latest_device_id);
    end
    annotation(figureHandle, 'textbox', [0.22, 0.95, 0.70, 0.04], ...
        'String', sprintf('THUMAC %s: %d neighbors online, %d seen in capture', ...
        selfLabel, summary.online_count, summary.seen_count), ...
        'EdgeColor', 'none', 'FontWeight', 'bold', 'FontSize', 13);
    if nargin >= 2 && ~isempty(outputFile)
        saveas(figureHandle, outputFile);
    end
end

function draw_panel(ax, peers, labels, isAngle)
    hold(ax, 'on');
    n = numel(peers);
    allValues = zeros(0, 1);
    for k = 1:n
        peer = peers(k);
        if isAngle
            center = peer.angle_mean_deg;
            values = center + mod(peer.angle_samples_deg - center + 180, 360) - 180;
            sigma = peer.angle_std_deg;
            p10 = center + peer.angle_p10_offset_deg;
            p90 = center + peer.angle_p90_offset_deg;
            units = 'deg';
        else
            center = peer.distance_mean_m;
            values = peer.distance_samples_m;
            sigma = peer.distance_std_m;
            p10 = peer.distance_p10_m;
            p90 = peer.distance_p90_m;
            units = 'm';
        end
        if isempty(values), continue; end
        if peer.online, color = [0.08, 0.35, 0.72];
        else, color = [0.55, 0.55, 0.55]; end
        % Plot at most 300 points per peer; every sample still enters stats.
        stride = max(1, ceil(numel(values) / 300));
        shown = values(1:stride:end);
        vertical = k + 0.20 * sin((1:numel(shown))' * 2.4);
        plot(ax, shown, vertical, '.', 'Color', [0.72, 0.78, 0.86], ...
            'MarkerSize', 5);
        plot(ax, [p10, p90], [k, k], '-', 'Color', [0.58, 0.76, 0.91], ...
            'LineWidth', 5);
        plot(ax, [center - sigma, center + sigma], [k, k], '-', ...
            'Color', color, 'LineWidth', 2);
        plot(ax, center, k, 'o', 'Color', color, 'MarkerFaceColor', color, ...
            'MarkerSize', 6);
        allValues = [allValues; shown(:); p10; p90; center - sigma; center + sigma];
        rowY = 1 - (k - 0.5) / n;
        text(ax, 1.03, rowY, sprintf('mean %.2f %s, sample SD %.2f %s, n=%d', ...
            center, units, sigma, units, peer.sample_count), ...
            'Units', 'normalized', 'VerticalAlignment', 'middle', ...
            'Clipping', 'off', 'FontSize', 9);
    end
    set(ax, 'YDir', 'reverse', 'YLim', [0.5, n + 0.5], ...
        'YTick', 1:n, 'YTickLabel', labels);
    if isempty(allValues)
        text(ax, 0.5, 0.5, 'No valid samples', 'Units', 'normalized', ...
            'HorizontalAlignment', 'center');
    else
        range = max(allValues) - min(allValues);
        padding = max(range * 0.08, 0.5);
        xlim(ax, [min(allValues) - padding, max(allValues) + padding]);
    end
    grid(ax, 'on');
    if isAngle
        title(ax, 'AoA distribution (unwrapped around circular mean)');
        xlabel(ax, 'Angle (degrees)');
    else
        title(ax, 'Distance distribution');
        xlabel(ax, 'Distance (m)');
    end
end
