function packet = thumac_profile_parse(frame)
%THUMAC_PROFILE_PARSE Decode wall-span and task CPU timing frames.

    frame = uint8(frame(:));
    frameLength = numel(frame);
    if frameLength == 208
        expectedVersions = 1;
        wordCount = 50;
        slotCount = 8;
    elseif frameLength == 136
        expectedVersions = 2;
        wordCount = 32;
        slotCount = 5;
    elseif frameLength == 144
        expectedVersions = [3, 4];
        wordCount = 34;
        slotCount = 5;
    else
        error('THUMAC:ProfileFrame', 'Invalid timing frame length.');
    end
    if ~isequal(frame(1:4), uint8([235; 144; frameLength - 4; 0])) || ...
            frame(end - 3) ~= 57 || frame(end - 2) ~= 1
        error('THUMAC:ProfileFrame', 'Invalid timing frame.');
    end
    if frame(end) ~= uint8(mod(sum(double(frame(3:end - 1))), 256))
        error('THUMAC:ProfileChecksum', 'Invalid timing checksum.');
    end

    words = zeros(wordCount, 1, 'uint32');
    for k = 1:wordCount
        first = 5 + 4 * (k - 1);
        bytes = uint32(frame(first:first + 3));
        words(k) = bytes(1) + bitshift(bytes(2), 8) + ...
            bitshift(bytes(3), 16) + bitshift(bytes(4), 24);
    end
    if ~ismember(words(1), expectedVersions)
        error('THUMAC:ProfileVersion', 'Unsupported timing version %u.', words(1));
    end
    packet.version = words(1);
    packet.uptime_ticks = words(2);
    names = {'uwb_init', 'aoa', 'imu', 'uwb_report', ...
        'uart_cmd', 'uwb_irq', 'timer0', 'timer1'};
    for k = 1:slotCount
        first = 3 + 6 * (k - 1);
        slot.calls = words(first);
        slot.total_cycles = uint64(words(first + 1)) + ...
            bitshift(uint64(words(first + 2)), 32);
        slot.min_cycles = words(first + 3);
        slot.max_cycles = words(first + 4);
        slot.task_switched_calls = words(first + 5);
        packet.(names{k}) = slot;
    end
    emptySlot = struct('calls', uint32(0), 'total_cycles', uint64(0), ...
        'min_cycles', uint32(0), 'max_cycles', uint32(0), ...
        'task_switched_calls', uint32(0));
    for k = slotCount + 1:numel(names)
        packet.(names{k}) = emptySlot;
    end
    packet.tdma_calc = emptySlot;
    if packet.version == 4
        % v4 reuses the second wire slot for the whole TDMA round calculation.
        packet.tdma_calc = packet.aoa;
        packet.aoa = emptySlot;
    end
    packet.idle_total_cycles = uint64(0);
    if packet.version >= 3
        packet.idle_total_cycles = uint64(words(33)) + bitshift(uint64(words(34)), 32);
    end
    packet.type = frame(end - 3);
    packet.status = frame(end - 2);
    packet.sequence = frame(end - 1);
    packet.crc = frame(end);
end
