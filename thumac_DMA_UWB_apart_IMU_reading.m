close all;clc;clear all;
% THUMAC UART check. Edit these settings, then click Run in MATLAB.
source = 'COM6';              % Serial port, or a .bin/.txt/.hex capture file
expectedNodeIds = [8 11];    % Active nodes for the two-board TDMA test.
expectedNodeCount = 2;
plotMatrix = true;
durationSeconds = 30;        % Live serial capture time
baudRate = 460800;
slotUs = 2500;                % Match SLOT_US reported by AT+MACCFG?
fileDurationSeconds = [];    % Old file without .mat: set actual capture time here
plotNeighbors = true;        % Show and save neighbor distribution chart
plotImu = true;              % Show accelerometer and gyroscope time series

% Results are printed below and remain in the workspace as "result".
    scriptDir = fileparts(mfilename('fullpath'));
    outputDir = fullfile(scriptDir, 'output', 'matlab');
    addpath(scriptDir);
    source = char(source);
    [~, ~, extension] = fileparts(source);
    isCaptureFile = any(strcmpi(extension, {'.bin', '.txt', '.hex'}));
    if isCaptureFile && ~isfile(source)
        sourceInScriptDir = fullfile(scriptDir, source);
        if isfile(sourceInScriptDir), source = sourceInScriptDir; end
        [sourceDir, sourceName, sourceExtension] = fileparts(source);
        if isempty(sourceDir) || strcmpi(sourceDir, scriptDir)
            savedCapture = fullfile(outputDir, [sourceName sourceExtension]);
            if ~isfile(source) && isfile(savedCapture), source = savedCapture; end
        end
    end
    captureDurationSeconds = [];
    chunkEndBytes = [];
    chunkEndTimesSeconds = [];

    if isCaptureFile
        if ~isfile(source)
            error('THUMAC:File', 'Capture file does not exist: %s', source);
        end
        if strcmpi(extension, '.bin')
            fid = fopen(source, 'rb');
            if fid < 0, error('THUMAC:File', 'Cannot open %s', source); end
            raw = fread(fid, Inf, '*uint8');
            fclose(fid);
        else
            hex = fileread(source);
            hex = regexprep(hex, '0[xX]', '');
            hex = regexprep(hex, '[\s,;:]', '');
            if isempty(hex) || mod(numel(hex), 2) ~= 0 || ...
                    isempty(regexp(hex, '^[0-9a-fA-F]+$', 'once'))
                error('THUMAC:Hex', ...
                    'Text file must contain only hex bytes (with optional separators).');
            end
            raw = uint8(hex2dec(reshape(hex, 2, [])'));
        end
        captureFile = source;
        metadataFile = [captureFile '.mat'];
        if isfile(metadataFile)
            metadata = load(metadataFile, 'captureDurationSeconds', ...
                'chunkEndBytes', 'chunkEndTimesSeconds', 'rawByteCount');
            if ~isfield(metadata, 'rawByteCount') || ...
                    metadata.rawByteCount ~= numel(raw)
                error('THUMAC:Timing', ...
                    'Timing metadata does not match the capture file: %s', metadataFile);
            end
            captureDurationSeconds = metadata.captureDurationSeconds;
            chunkEndBytes = metadata.chunkEndBytes;
            chunkEndTimesSeconds = metadata.chunkEndTimesSeconds;
        elseif ~isempty(fileDurationSeconds)
            captureDurationSeconds = fileDurationSeconds;
        end
    else
        if ~isscalar(durationSeconds) || ~isnumeric(durationSeconds) || ...
                ~isfinite(durationSeconds) || durationSeconds <= 0
            error('THUMAC:Duration', 'Capture duration must be positive seconds.');
        end
        fprintf('Capturing %s at %d baud for %.1f seconds...\n', ...
            source, baudRate, durationSeconds);
        serialDevice = serialport(source, baudRate, 'DataBits', 8, ...
            'Parity', 'none', 'StopBits', 1, 'FlowControl', 'none');
        serialCleanup = onCleanup(@() delete(serialDevice));
        flush(serialDevice, 'input');
        chunks = cell(0, 1);
        chunkEndBytes = zeros(0, 1);
        chunkEndTimesSeconds = zeros(0, 1);
        totalBytes = 0;
        timer = tic;
        while toc(timer) < durationSeconds
            available = serialDevice.NumBytesAvailable;
            if available > 0
                block = uint8(read(serialDevice, available, 'uint8'));
                chunks{end + 1, 1} = block(:);
                totalBytes = totalBytes + numel(block);
                chunkEndBytes(end + 1, 1) = totalBytes;
                chunkEndTimesSeconds(end + 1, 1) = toc(timer);
            else
                pause(0.01);
            end
        end
        available = serialDevice.NumBytesAvailable;
        if available > 0
            block = uint8(read(serialDevice, available, 'uint8'));
            chunks{end + 1, 1} = block(:);
            totalBytes = totalBytes + numel(block);
            chunkEndBytes(end + 1, 1) = totalBytes;
            chunkEndTimesSeconds(end + 1, 1) = toc(timer);
        end
        captureDurationSeconds = toc(timer);
        if isempty(chunks), raw = zeros(0, 1, 'uint8');
        else, raw = vertcat(chunks{:}); end

        ensure_output_dir(outputDir);
        captureFile = fullfile(outputDir, ...
            ['thumac_capture_' datestr(now, 'yyyymmdd_HHMMSS') '.bin']);
        fid = fopen(captureFile, 'wb');
        if fid < 0, error('THUMAC:File', 'Cannot save %s', captureFile); end
        written = fwrite(fid, raw, 'uint8');
        fclose(fid);
        if written ~= numel(raw)
            error('THUMAC:File', 'Incomplete capture file: %s', captureFile);
        end
        rawByteCount = numel(raw);
        save([captureFile '.mat'], 'captureDurationSeconds', ...
            'chunkEndBytes', 'chunkEndTimesSeconds', 'rawByteCount');
        clear serialCleanup serialDevice
    end

    result = thumac_parse_stream(raw);
    result.source = source;
    result.capture_file = captureFile;
    result.matrix_quality = thumac_matrix_quality(result.matrix, ...
        expectedNodeIds, expectedNodeCount);
    result.neighbors = thumac_neighbor_stats(result.uwb);
    result.profile_window = thumac_profile_window(result.profile);
    result.neighbor_plot_file = '';
    if ~isempty(captureDurationSeconds)
        result.frequency = thumac_measure_frequency(result, ...
            captureDurationSeconds, chunkEndBytes, chunkEndTimesSeconds, slotUs);
    else
        result.frequency = [];
    end

    s = result.stats;
    fprintf('\n=== THUMAC UART result ===\n');
    fprintf('Raw bytes: %d | IMU: %d | UWB: %d | matrices: %d | diagnostics: %d | timing: %d\n', ...
        result.raw_byte_count, s.imu_packet_num, s.uwb_packet_num, ...
        s.matrix_packet_num, s.diag_packet_num, s.profile_packet_num);
    fprintf('Checksum errors: %d | Bad length/type: %d/%d | Skipped bytes: %d | Partial tail: %d\n', ...
        s.crc_errors, s.invalid_length, s.invalid_type, ...
        s.discarded_bytes, s.incomplete_tail_bytes);
    if isempty(result.matrix) || ~isempty(result.imu) || ~isempty(result.uwb)
        fprintf('Estimated missing IDs IMU/UWB: %d/%d | Duplicate IDs: %d/%d | Large jumps: %d/%d\n', ...
            s.imu_missing_estimate, s.uwb_missing_estimate, ...
            s.imu_duplicate_ids, s.uwb_duplicate_ids, ...
            s.imu_large_jumps, s.uwb_large_jumps);
        fprintf('UWB ID reset candidates: %d (ID returned to 1 outside normal 0->1 wrap)\n', ...
            s.uwb_reset_candidates);
    end
    if s.diag_packet_num > 0
        fprintf('Diagnostic sequence: estimated missing %d, duplicates %d\n', ...
            s.diag_missing_estimate, s.diag_duplicate_ids);
    end
    if s.profile_packet_num > 0
        fprintf('Timing sequence: estimated missing %d, duplicates %d\n', ...
            s.profile_missing_estimate, s.profile_duplicate_ids);
    end
    if isempty(result.matrix) || ~isempty(result.imu) || ~isempty(result.uwb)
        if isempty(result.frequency)
            fprintf('Frequency unavailable: set fileDurationSeconds at the top for old files.\n');
        else
            f = result.frequency;
            fprintf('Measured over %.3f s (valid frames only):\n', f.capture_duration_seconds);
            streamNames = {'IMU', 'UWB'};
            streams = {f.imu, f.uwb};
            for streamIndex = 1:2
                stream = streams{streamIndex};
                fprintf('%s: %.2f Hz / target %.2f Hz (%.1f%%), %d valid frames\n', ...
                    streamNames{streamIndex}, stream.average_hz, stream.target_hz, ...
                    stream.target_percent, stream.valid_frames);
                if ~isempty(stream.per_second_counts)
                    counts = stream.per_second_counts;
                    fprintf('  Complete 1 s windows: min %d, mean %.1f, max %d frames/s; below target %d/%d\n', ...
                        min(counts), mean(counts), max(counts), ...
                        sum(counts < stream.target_hz), numel(counts));
                end
            end
        end
    end
    if ~isempty(result.imu)
        fprintf('Last IMU: ID=%d stamp=%d gyro=[%d %d %d] acc=[%d %d %d]\n', ...
            result.imu(end).msg_id, result.imu(end).raw_imu_stamp, ...
            result.imu(end).raw_gyr_x, result.imu(end).raw_gyr_y, ...
            result.imu(end).raw_gyr_z, result.imu(end).raw_acc_x, ...
            result.imu(end).raw_acc_y, result.imu(end).raw_acc_z);
    end
    if ~isempty(result.uwb)
        last = result.uwb(end);
        fprintf('Last UWB: report sequence=%d self ID=%u | online neighbors=%d | seen in capture=%d\n', ...
            last.msg_id, last.dev_id, result.neighbors.online_count, ...
            result.neighbors.seen_count);
    end
    if ~isempty(result.matrix_quality)
        show_matrix_quality(result, captureDurationSeconds, plotMatrix);
    end
    if isempty(result.matrix_quality) && result.neighbors.seen_count == 0
        fprintf('No neighbors reported in this capture.\n');
    elseif result.neighbors.seen_count > 0
        fprintf('Neighbor measurements: distance in m, AoA in signed degrees [-180,180).\n');
        fprintf('Online means present in the last valid UWB frame; statistics use the full capture.\n');
        fprintf('Angle mean/SD and P10-P90 account for the +/-180 degree wrap.\n');
        if ~isempty(result.neighbors.raw_angle_min_deg)
            fprintf('Observed raw AoA range: %d to %d deg\n', ...
                result.neighbors.raw_angle_min_deg, result.neighbors.raw_angle_max_deg);
        end
        showSwarm = any([result.neighbors.peers.swarm_id] ~= 0);
        for peerIndex = 1:result.neighbors.seen_count
            peer = result.neighbors.peers(peerIndex);
            if peer.online, state = 'ONLINE';
            else, state = 'seen earlier'; end
            if showSwarm
                peerLabel = sprintf('swarm=%d peer=%d', peer.swarm_id, peer.dev_id);
            else
                peerLabel = sprintf('peer=%d', peer.dev_id);
            end
            fprintf('  %s %s | present %d (%.1f%%), range %d (%.1f%%), AoA %d (%.1f%%), last seen %d frames ago\n', ...
                peerLabel, state, peer.sample_count, peer.report_presence_percent, ...
                peer.range_count, peer.range_report_percent, ...
                peer.angle_count, peer.angle_report_percent, peer.last_seen_age_frames);
            if peer.range_count > 0
                fprintf('    last distance %.2f m\n', peer.latest_distance_m);
                fprintf('    distance mean %.2f +/- %.2f m, P10/median/P90 %.2f/%.2f/%.2f m, min/max %.2f/%.2f m\n', ...
                    peer.distance_mean_m, peer.distance_std_m, ...
                    peer.distance_p10_m, peer.distance_median_m, ...
                    peer.distance_p90_m, peer.distance_min_m, peer.distance_max_m);
            end
            if peer.angle_count > 0
                fprintf('    last angle %.1f deg\n', peer.latest_angle_deg);
                fprintf('    angle circular mean %.1f +/- %.1f deg, P10-P90 offsets %.1f to %.1f deg, concentration R=%.2f\n', ...
                    peer.angle_mean_deg, peer.angle_std_deg, ...
                    peer.angle_p10_offset_deg, peer.angle_p90_offset_deg, ...
                    peer.angle_resultant_length);
                if peer.angle_resultant_length < 0.2
                    fprintf('    Angle directions are widely spread; the circular mean is unstable.\n');
                end
            end
        end
    end
    if plotNeighbors && (isempty(result.matrix_quality) || ~isempty(result.uwb))
        try
            ensure_output_dir(outputDir);
            [~, captureName, captureExt] = fileparts(captureFile);
            plotFile = fullfile(outputDir, [captureName captureExt '.neighbors.png']);
            thumac_plot_neighbors(result.neighbors, plotFile);
            result.neighbor_plot_file = plotFile;
            fprintf('Neighbor chart: %s\n', plotFile);
        catch plotError
            warning('THUMAC:Plot', 'Could not draw neighbor chart: %s', plotError.message);
        end
    end
    if plotImu && ~isempty(result.imu)
        try
            draw_imu_series(result.imu, result.frequency);
        catch plotError
            warning('THUMAC:Plot', 'Could not draw IMU chart: %s', plotError.message);
        end
    end
    if ~isempty(result.diag)
        show_tdma_tx_diagnostics(result.diag([result.diag.version] >= 3));
    end
    if numel(result.diag) >= 2
        firstDiag = result.diag(1);
        lastDiag = result.diag(end);
        counterNames = {'timer0_events', 'timer1_events', ...
            'timer_rx_pending', 'timer_tx_attempts', 'timer_tx_failures', ...
            'mac_tx_attempts', 'mac_tx_failures', 'tx_ok', 'rx_timeouts', ...
            'rx_errors', 'chip_irq_events', 'chip_service_calls', ...
            'superframes', 'report_calls', 'uart_dropped_frames', ...
            'uart_start_errors', 'uwb_event_overflow'};
        diagDelta = struct();
        for fieldIndex = 1:numel(counterNames)
            name = counterNames{fieldIndex};
            diagDelta.(name) = mod(double(lastDiag.(name)) - ...
                double(firstDiag.(name)), 2^32);
        end
        diagSpan = mod(double(lastDiag.uptime_ticks) - ...
            double(firstDiag.uptime_ticks), 2^32) / 1024;
        fprintf('Diagnostics over %.1f s (%d snapshots):\n', ...
            diagSpan, numel(result.diag));
        fprintf('  UWB timer0/timer1: %.0f/%.0f | RX pending at timer: %.0f\n', ...
            diagDelta.timer0_events, diagDelta.timer1_events, ...
            diagDelta.timer_rx_pending);
        fprintf('  Delayed TX attempts/failures: timer %.0f/%.0f, MAC %.0f/%.0f | TX OK: %.0f\n', ...
            diagDelta.timer_tx_attempts, diagDelta.timer_tx_failures, ...
            diagDelta.mac_tx_attempts, diagDelta.mac_tx_failures, ...
            diagDelta.tx_ok);
        fprintf('  RX timeout/error: %.0f/%.0f | superframes/report calls: %.0f/%.0f\n', ...
            diagDelta.rx_timeouts, diagDelta.rx_errors, ...
            diagDelta.superframes, diagDelta.report_calls);
        fprintf('  Chip IRQ/service: %.0f/%.0f | UART dropped/start errors: %.0f/%.0f | UWB queue overflow: %.0f\n', ...
            diagDelta.chip_irq_events, diagDelta.chip_service_calls, ...
            diagDelta.uart_dropped_frames, diagDelta.uart_start_errors, ...
            diagDelta.uwb_event_overflow);
        fprintf('  Max chip queue wait: %.1f us | max timer0 handler: %.1f us (64 MHz cycle counter)\n', ...
            double(max([result.diag.max_chip_queue_cycles])) / 64, ...
            double(max([result.diag.max_timer0_cycles])) / 64);
        hasTimingV2 = any([result.diag.version] == 2);
        if hasTimingV2
            v2 = result.diag([result.diag.version] == 2);
            tickUs = 1000 / double(v2(end).timer_ticks_per_ms);
            fprintf('  Timer0 timing maxima: entry late %.1f us, pre-TX %.1f us, start-TX call %.1f us\n', ...
                double(max([v2.max_timer0_entry_late_ticks])) * tickUs, ...
                double(max([v2.max_timer0_pre_tx_cycles])) / 64, ...
                double(max([v2.max_timer0_start_tx_cycles])) / 64);
        end
        for k = 2:numel(result.diag)
            previous = result.diag(k - 1);
            current = result.diag(k);
            elapsed = mod(double(current.uptime_ticks) - ...
                double(previous.uptime_ticks), 2^32) / 1024;
            completed = mod(double(current.superframes) - ...
                double(previous.superframes), 2^32);
            timerFail = mod(double(current.timer_tx_failures) - ...
                double(previous.timer_tx_failures), 2^32);
            macFail = mod(double(current.mac_tx_failures) - ...
                double(previous.mac_tx_failures), 2^32);
            rxTimeout = mod(double(current.rx_timeouts) - ...
                double(previous.rx_timeouts), 2^32);
            rxPending = mod(double(current.timer_rx_pending) - ...
                double(previous.timer_rx_pending), 2^32);
            uartDrop = mod(double(current.uart_dropped_frames) - ...
                double(previous.uart_dropped_frames), 2^32);
            if completed < 8 * elapsed || timerFail > 0 || macFail > 0 || ...
                    rxTimeout > 0 || uartDrop > 0 || rxPending > 0
                fprintf('  Interval %2d: %.1f s, superframes %.0f, timer/mac TX failures %.0f/%.0f, RX pending/timeout %.0f/%.0f, UART drop %.0f\n', ...
                    k - 1, elapsed, completed, timerFail, macFail, ...
                    rxPending, rxTimeout, uartDrop);
                fprintf('    Max chip queue wait %.1f us, timer0 handler %.1f us\n', ...
                    double(current.max_chip_queue_cycles) / 64, ...
                    double(current.max_timer0_cycles) / 64);
                if current.version == 2 && timerFail > 0
                    tickUs = 1000 / double(current.timer_ticks_per_ms);
                    fprintf('    Failed TX timing: entry late max %.1f us, pre-TX max %.1f us, start-TX call max %.1f us, stage mask 0x%X (A1/A2/R1/D1 = bits 0/1/2/3)\n', ...
                        double(current.max_failed_entry_late_ticks) * tickUs, ...
                        double(current.max_failed_pre_tx_cycles) / 64, ...
                        double(current.max_failed_start_tx_cycles) / 64, ...
                        current.failed_tx_stage_mask);
                end
            end
        end
    elseif numel(result.diag) == 1
        fprintf('One diagnostic snapshot captured; use a longer capture for counter differences.\n');
    end
    if ~isempty(result.profile)
        profile = result.profile(end);
        if profile.version >= 2 && result.profile_window.available
            window = result.profile_window;
            fprintf('FreeRTOS task time over %.2f s between %d snapshots (weighted by calls):\n', ...
                window.window_seconds, window.snapshot_count);
            fprintf('  Other tasks excluded; interrupts returning to the same task remain included.\n');
            names = fieldnames(window.slots);
            for k = 1:numel(names)
                slot = window.slots.(names{k});
                if slot.calls == 0
                    fprintf('  %-11s no samples in this window\n', names{k});
                    continue;
                end
                bootSlot = profile.(names{k});
                fprintf('  %-11s n=%.0f, mean %.1f us, task-switched %.1f%% | since-boot min/max %.1f/%.1f us\n', ...
                    names{k}, slot.calls, slot.mean_us, ...
                    slot.task_switched_percent, ...
                    double(bootSlot.min_cycles) / 64, ...
                    double(bootSlot.max_cycles) / 64);
            end
            if profile.version >= 3
                fprintf('  %-11s total %.3f s | %.2f%% of window\n', ...
                    'idle', window.idle_seconds, window.idle_percent);
            end
        else
            if profile.version >= 2
                fprintf('Task timing needs at least two snapshots from the same boot; captured %d.\n', ...
                    numel(result.profile));
            else
                fprintf('Task/IRQ wall-span timing since boot (%d snapshots, 64 MHz):\n', ...
                    numel(result.profile));
                names = {'uwb_init', 'aoa', 'imu', 'uwb_report', ...
                    'uart_cmd', 'uwb_irq', 'timer0', 'timer1'};
                for k = 1:numel(names)
                    slot = profile.(names{k});
                    if slot.calls == 0
                        fprintf('  %-11s no samples\n', names{k});
                        continue;
                    end
                    fprintf('  %-11s n=%u, mean %.1f us, min/max %.1f/%.1f us', ...
                        names{k}, slot.calls, ...
                        double(slot.total_cycles) / double(slot.calls) / 64, ...
                        double(slot.min_cycles) / 64, double(slot.max_cycles) / 64);
                    if k <= 5
                        fprintf(', task-switched %.1f%%\n', ...
                            100 * double(slot.task_switched_calls) / double(slot.calls));
                    else
                        fprintf(' (IRQ)\n');
                    end
                end
            end
        end
    end
    if result.both_streams_present
        fprintf('Both IMU and UWB frames were decoded. Inspect values and error counters above.\n');
    elseif isempty(result.matrix_quality)
        fprintf('One or both frame types were absent in this capture.\n');
    end
    fprintf('Raw capture: %s\n', result.capture_file);

function ensure_output_dir(outputDir)
    if ~isfolder(outputDir)
        [ok, message] = mkdir(outputDir);
        if ~ok, error('THUMAC:File', 'Cannot create %s: %s', outputDir, message); end
    end
end

function show_tdma_tx_diagnostics(diag)
    if numel(diag) < 2, return; end
    % Use the most recent uninterrupted capture from one device.
    start = 1;
    for k = 2:numel(diag)
        if diag(k).device_id ~= diag(k-1).device_id || ...
                diag(k).version ~= diag(k-1).version || ...
                diag(k).uptime_ticks < diag(k-1).uptime_ticks
            start = k;
        end
    end
    if start == numel(diag), return; end
    diag = diag(start:end);
    delta = @(name) mod(diff(double([diag.(name)])), 2^32);
    slots = delta('tdma_tx_slots');
    attempts = delta('timer_tx_attempts');
    failed = delta('timer_tx_failures');
    done = delta('tx_ok');
    warmup = delta('tdma_tx_warmup');
    noSync = delta('tdma_tx_no_sync');
    noTarget = delta('tdma_tx_no_target');
    unlocked = delta('tdma_tx_unlocked');
    badLead = delta('tdma_tx_bad_lead');
    rxPending = delta('timer_rx_pending');
    refRx = delta('tdma_ref_rx');
    rebases = delta('tdma_root_rebases');
    resyncFailures = delta('tdma_resync_failures');
    peak = double([diag(2:end).tdma_max_sync_error_us]);
    fprintf('\n=== TDMA TX diagnostics, node %u ===\n', diag(end).device_id);
    fprintf('  Reference ID %u at end | Own slots %d | TX attempts %d | start failures %d | TX OK %d\n', ...
        diag(end).tdma_ref_id, sum(slots), sum(attempts), sum(failed), sum(done));
    fprintf('  Skipped: warmup %d | no reference lock %d | no target %d | sync error limit %d | lead time %d\n', ...
        sum(warmup), sum(noSync), sum(noTarget), sum(unlocked), sum(badLead));
    fprintf('  RX pending at TX slot: %d\n', sum(rxPending));
    fprintf('  Reference RX %d | resync failures %d | root rebases %d | peak sync error %.0f us\n', ...
        sum(refRx), sum(resyncFailures), sum(rebases), max(peak));
    fprintf('  Interval details (one row per diagnostic snapshot interval):\n');
    seconds = (double([diag(2:end).uptime_ticks]) - double(diag(1).uptime_ticks)) / 1024;
    disp(table(seconds.', double([diag(2:end).tdma_ref_id]).', slots.', ...
        unlocked.', badLead.', rxPending.', attempts.', failed.', done.', ...
        refRx.', rebases.', peak.', 'VariableNames', ...
        {'Time_s', 'RefID', 'Slots', 'SyncLimit', 'LeadTime', 'RxPending', ...
        'Attempts', 'StartFail', 'TxOK', 'RefRx', 'RootRebases', 'MaxSyncError_us'}));
    if diag(end).version < 4, return; end

    fprintf('  StartFail stages: write data %d | set delay %d | set length %d | open TX %d | start command %d\n', ...
        sum(delta('tx_write_data_fail')), sum(delta('tx_set_delay_fail')), ...
        sum(delta('tx_set_length_fail')), sum(delta('tx_open_fail')), sum(delta('tx_start_fail')));
    hpdwarn = delta('tx_hpdwarn');
    txerr = delta('tx_txerr');
    fprintf('  DW3000 start failure flags: HPDWARN %d | TXERR %d\n', sum(hpdwarn), sum(txerr));
    windows = diag(2:end);
    lastFailure = find([windows.tx_rejected_samples] > 0, 1, 'last');
    if ~isempty(lastFailure)
        last = windows(lastFailure);
        fprintf('  Last rejected start: SYS_STATUS_LO=0x%08X | SYS_STATE_LO=0x%08X\n', ...
            last.tx_last_fail_status, last.tx_last_fail_state);
    end
    print_tx_lead(windows, 'tx_accepted_', 'Accepted starts');
    print_tx_lead(windows, 'tx_rejected_', 'Rejected starts');
    if diag(end).version >= 5
        fprintf('  nRF52840 CPU-cycle timing (64 MHz), mean/max in us\n');
        print_tx_cycles(windows, 'tx_accepted_', 'Accepted starts');
        print_tx_cycles(windows, 'tx_rejected_', 'Rejected starts');
    end
    if diag(end).version >= 7
        if diag(end).device_id == diag(end).tdma_ref_id
            fprintf('  Reference TIMER1 rate correction: %+d ppm | estimate updates %d\n', ...
                diag(end).reference_rate_ppm, sum(delta('reference_rate_updates')));
        end
        fprintf('  RX by antenna state at IRQ: A1 OK %d / error %d | A2 OK %d / error %d\n', ...
            sum(delta('antenna1_rx_ok')), sum(delta('antenna1_rx_error')), ...
            sum(delta('antenna2_rx_ok')), sum(delta('antenna2_rx_error')));
    end
end

function print_tx_cycles(windows, prefix, label)
    sampleField = [prefix 'samples'];
    samples = double([windows.(sampleField)]);
    active = samples > 0;
    if ~any(active), return; end
    windows = windows(active);
    samples = samples(active);
    stages = {'dispatch', 'slot', 'precheck', 'clear_rx', ...
        'write_data', 'configure', 'start_call', 'to_start'};
    labels = {'timer to MAC task', 'MAC task to TX handler', 'build packet and precheck', ...
        'clear RX/radio', 'write TX data (382 B)', 'configure TX', ...
        'start call (includes result checks)', 'timer to start call'};
    if windows(end).version >= 6
        stages = [stages, {'read_clock', 'adjust_timer', 'other_irq', 'notify'}];
        labels = [labels, {'IRQ read DW3000 clock', 'IRQ adjust local timer', ...
            'remaining IRQ work before notify', 'notify to MAC task'}];
    end
    fprintf('    %s (%d)\n', label, sum(samples));
    for k = 1:numel(stages)
        field = [prefix 'cycles_' stages{k}];
        values = double([windows.([field '_avg'])]);
        peaks = double([windows.([field '_max'])]);
        fprintf('      %s %.2f / %.2f\n', labels{k}, ...
            sum(values .* samples) / (64 * sum(samples)), max(peaks) / 64);
    end
end

function print_tx_lead(windows, prefix, label)
    values = @(name) double([windows.([prefix name])]);
    samples = values('samples');
    keep = samples > 0;
    if ~any(keep)
        fprintf('  %s: no lead samples\n', label);
        return;
    end
    windows = windows(keep);
    values = @(name) double([windows.([prefix name])]) / 63897.6;
    fprintf(['  %s (%d): lead min/max in us, timer %.1f/%.1f | task %.1f/%.1f | command %.1f/%.1f\n' ...
        '    Max elapsed in us: timer to task %.1f | task to command %.1f\n'], ...
        label, sum(samples), min(values('timer_min')), max(values('timer_max')), ...
        min(values('task_min')), max(values('task_max')), ...
        min(values('command_min')), max(values('command_max')), ...
        max(values('dispatch_max')), max(values('prepare_max')));
end

function show_matrix_quality(result, durationSeconds, plotMatrix)
    q = result.matrix_quality;
    s = result.stats;
    fprintf('\n=== TDMA timestamp coverage ===\n');
    fprintf('Observer ID %d | expected nodes %d | observed IDs %s\n', ...
        q.observer_id, q.expected_count, mat2str(q.observed_ids));
    if ~isempty(durationSeconds)
        fprintf('Matrix rate %.2f Hz\n', q.frame_count / durationSeconds);
    end
    fprintf('Matrix sequence: estimated missing %d, duplicates %d, large jumps %d\n', ...
        s.matrix_missing_estimate, s.matrix_duplicate_ids, s.matrix_large_jumps);
    if ~isempty(q.local_tx_count)
        fprintf('Observer TX timestamp %d/%d frames\n', q.local_tx_count, q.frame_count);
    end
    for k = 1:numel(q.peer_ids)
        fprintf('Observer RX from ID %d: %d/%d frames (%.1f%%)\n', ...
            q.peer_ids(k), q.local_rx_count(k), q.frame_count, q.local_rx_percent(k));
    end
    fprintf('Complete timestamp sets for analyzed IDs %s: %d/%d frames\n', ...
        mat2str(q.node_ids), q.complete_frame_count, q.frame_count);
    if ~q.expected_nodes_observed
        fprintf('Coverage incomplete: the expected node set was not fully observed.\n');
    elseif q.all_sampled_frames_complete && s.matrix_missing_estimate == 0 && ...
            s.matrix_duplicate_ids == 0 && s.matrix_large_jumps == 0 && s.crc_errors == 0
        fprintf('All expected timestamps present in every sampled frame.\n');
    else
        fprintf('Timestamp or serial frame gaps were detected.\n');
    end
    labels = arrayfun(@(id) sprintf('ID%d', id), q.node_ids, 'UniformOutput', false);
    if isempty(labels), return; end
    fprintf('Link coverage when the receiver row was observable (rows RX, columns TX)\n');
    disp(array2table(q.link_when_observed_percent, ...
        'RowNames', labels, 'VariableNames', labels));
    fprintf('Observable row counts, in ID order: %s\n', mat2str(q.row_observed_count));
    if plotMatrix
        figure('Name', 'TDMA timestamp coverage');
        chart = heatmap(labels, labels, q.link_when_observed_percent);
        chart.ColorLimits = [0 100];
        chart.MissingDataLabel = 'Unobserved or self';
        chart.Title = 'Timestamp presence when the receiver row was observable (%)';
        chart.XLabel = 'Sender (TX)';
        chart.YLabel = 'Receiver (RX)';
    end
end

function draw_imu_series(imu, frequency)
    hasCaptureTimes = ~isempty(frequency) && ~isempty(frequency.imu.frame_times_seconds);
    if hasCaptureTimes
        x = frequency.imu.frame_times_seconds;
        xLabel = 'Time since capture start (s)';
    else
        x = (1:numel(imu))';
        xLabel = 'IMU frame number';
    end

    acceleration = double([[imu.raw_acc_x]; [imu.raw_acc_y]; [imu.raw_acc_z]]).';
    angularRate = double([[imu.raw_gyr_x]; [imu.raw_gyr_y]; [imu.raw_gyr_z]]).';
    imuFigure = figure('Name', 'THUMAC IMU time series', ...
        'NumberTitle', 'off', 'Color', 'w');

    accAxes = subplot(2, 1, 1, 'Parent', imuFigure);
    plot(accAxes, x, acceleration(:, 1), '.-', x, acceleration(:, 2), '.-', ...
        x, acceleration(:, 3), '.-', 'MarkerSize', 3);
    title(accAxes, 'Accelerometer');
    ylabel(accAxes, 'Raw counts');
    legend(accAxes, {'X', 'Y', 'Z'}, 'Location', 'best');
    grid(accAxes, 'on');

    gyroAxes = subplot(2, 1, 2, 'Parent', imuFigure);
    plot(gyroAxes, x, angularRate(:, 1), '.-', x, angularRate(:, 2), '.-', ...
        x, angularRate(:, 3), '.-', 'MarkerSize', 3);
    title(gyroAxes, 'Gyroscope');
    xlabel(gyroAxes, xLabel);
    ylabel(gyroAxes, 'Raw counts');
    legend(gyroAxes, {'X', 'Y', 'Z'}, 'Location', 'best');
    grid(gyroAxes, 'on');

    linkaxes([accAxes, gyroAxes], 'x');
    if hasCaptureTimes
        xlim(gyroAxes, [0, frequency.capture_duration_seconds]);
    end
end
