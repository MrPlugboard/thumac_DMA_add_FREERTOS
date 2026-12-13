function summary = thumac_profile_window(profiles)
%THUMAC_PROFILE_WINDOW Summarize task time between valid v2-v4 snapshots.
% Cumulative counters require subtraction; averaging snapshot means is wrong.

    summary = struct('available', false, 'window_seconds', 0, ...
        'snapshot_count', 0, 'slots', struct(), 'idle_seconds', NaN, 'idle_percent', NaN);
    if isempty(profiles), return; end
    profiles = profiles(ismember([profiles.version], [2, 3, 4]));
    if numel(profiles) < 2, return; end

    names = {'uwb_init', 'aoa', 'imu', 'uwb_report', 'uart_cmd'};
    if profiles(end).version == 4
        names{2} = 'tdma_calc';
    end
    segmentStart = 1;
    for k = 2:numel(profiles)
        uptimeWentBack = profiles(k).uptime_ticks < profiles(k - 1).uptime_ticks;
        nearTickWrap = double(profiles(k - 1).uptime_ticks) > 2^32 - 120 * 1024;
        reset = profiles(k).version ~= profiles(k - 1).version || ...
            (uptimeWentBack && ~nearTickWrap);
        if profiles(k).version >= 3 && profiles(k).version == profiles(k - 1).version
            reset = reset || profiles(k).idle_total_cycles < profiles(k - 1).idle_total_cycles;
        end
        for j = 1:numel(names)
            now = profiles(k).(names{j});
            before = profiles(k - 1).(names{j});
            reset = reset || now.total_cycles < before.total_cycles;
        end
        if reset, segmentStart = k; end
    end
    profiles = profiles(segmentStart:end);
    if numel(profiles) < 2, return; end

    first = profiles(1);
    last = profiles(end);
    summary.window_seconds = mod(double(last.uptime_ticks) - ...
        double(first.uptime_ticks), 2^32) / 1024;
    summary.snapshot_count = numel(profiles);
    summary.available = summary.window_seconds > 0;
    if ~summary.available, return; end

    if last.version >= 3
        idleCycles = last.idle_total_cycles - first.idle_total_cycles;
        summary.idle_seconds = double(idleCycles) / 64e6;
        summary.idle_percent = 100 * summary.idle_seconds / summary.window_seconds;
    end

    for j = 1:numel(names)
        name = names{j};
        before = first.(name);
        after = last.(name);
        slot.calls = mod(double(after.calls) - double(before.calls), 2^32);
        slot.total_cycles = double(after.total_cycles - before.total_cycles);
        slot.task_switched_calls = mod(double(after.task_switched_calls) - ...
            double(before.task_switched_calls), 2^32);
        if slot.calls > 0
            slot.mean_us = slot.total_cycles / slot.calls / 64;
            slot.task_switched_percent = 100 * slot.task_switched_calls / slot.calls;
        else
            slot.mean_us = NaN;
            slot.task_switched_percent = NaN;
        end
        intervalCount = numel(profiles) - 1;
        slot.interval_mean_us = NaN(intervalCount, 1);
        for k = 2:numel(profiles)
            previous = profiles(k - 1).(name);
            current = profiles(k).(name);
            calls = mod(double(current.calls) - double(previous.calls), 2^32);
            if calls > 0
                cycles = double(current.total_cycles - previous.total_cycles);
                slot.interval_mean_us(k - 1) = cycles / calls / 64;
            end
        end
        summary.slots.(name) = slot;
    end
end
