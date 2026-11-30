function packet = thumac_diag_parse(frame)
%THUMAC_DIAG_PARSE Decode firmware diagnostic frames (v1: 92 B, v2: 124 B).

    frame = uint8(frame(:));
    frameLength = numel(frame);
    if ~ismember(frameLength, [92, 124]) || ...
            ~isequal(frame(1:4), uint8([235; 144; frameLength - 4; 0])) || ...
            frame(end - 3) ~= 56 || frame(end - 2) ~= 1
        error('THUMAC:DiagnosticFrame', 'Invalid diagnostic frame.');
    end
    if frame(end) ~= uint8(mod(sum(double(frame(3:end - 1))), 256))
        error('THUMAC:DiagnosticChecksum', 'Invalid diagnostic checksum.');
    end

    names = {'version', 'uptime_ticks', 'timer0_events', 'timer1_events', ...
        'timer_rx_pending', 'timer_tx_attempts', 'timer_tx_failures', ...
        'mac_tx_attempts', 'mac_tx_failures', 'tx_ok', 'rx_timeouts', ...
        'rx_errors', 'chip_irq_events', 'chip_service_calls', ...
        'max_chip_queue_cycles', 'max_timer0_cycles', 'superframes', ...
        'report_calls', 'uart_dropped_frames', 'uart_start_errors', ...
        'uwb_event_overflow'};
    extraNames = {'max_timer0_entry_late_ticks', ...
        'max_failed_entry_late_ticks', 'max_timer0_pre_tx_cycles', ...
        'max_failed_pre_tx_cycles', 'max_timer0_start_tx_cycles', ...
        'max_failed_start_tx_cycles', 'failed_tx_stage_mask', ...
        'timer_ticks_per_ms'};
    if frameLength == 124
        names = [names, extraNames];
    end
    for k = 1:numel(names)
        first = 5 + 4 * (k - 1);
        b = uint32(frame(first:first + 3));
        packet.(names{k}) = b(1) + bitshift(b(2), 8) + ...
            bitshift(b(3), 16) + bitshift(b(4), 24);
    end
    if (frameLength == 92 && packet.version ~= 1) || ...
            (frameLength == 124 && packet.version ~= 2)
        error('THUMAC:DiagnosticVersion', 'Unsupported diagnostic version %u.', ...
            packet.version);
    end
    if frameLength == 92
        for k = 1:numel(extraNames)
            packet.(extraNames{k}) = uint32(0);
        end
    end
    packet.type = frame(end - 3);
    packet.status = frame(end - 2);
    packet.sequence = frame(end - 1);
    packet.crc = frame(end);
end
