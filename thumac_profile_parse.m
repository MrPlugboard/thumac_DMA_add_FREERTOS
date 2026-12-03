function packet = thumac_profile_parse(frame)
%THUMAC_PROFILE_PARSE Decode the 208-byte experimental timing frame.

    frame = uint8(frame(:));
    if numel(frame) ~= 208 || ...
            ~isequal(frame(1:4), uint8([235; 144; 204; 0])) || ...
            frame(205) ~= 57 || frame(206) ~= 1
        error('THUMAC:ProfileFrame', 'Invalid timing frame.');
    end
    if frame(208) ~= uint8(mod(sum(double(frame(3:207))), 256))
        error('THUMAC:ProfileChecksum', 'Invalid timing checksum.');
    end

    words = zeros(50, 1, 'uint32');
    for k = 1:50
        first = 5 + 4 * (k - 1);
        bytes = uint32(frame(first:first + 3));
        words(k) = bytes(1) + bitshift(bytes(2), 8) + ...
            bitshift(bytes(3), 16) + bitshift(bytes(4), 24);
    end
    if words(1) ~= 1
        error('THUMAC:ProfileVersion', 'Unsupported timing version %u.', words(1));
    end
    packet.version = words(1);
    packet.uptime_ticks = words(2);
    names = {'uwb_init', 'aoa', 'imu', 'uwb_report', ...
        'uart_cmd', 'uwb_irq', 'timer0', 'timer1'};
    for k = 1:numel(names)
        first = 3 + 6 * (k - 1);
        slot.calls = words(first);
        slot.total_cycles = uint64(words(first + 1)) + ...
            bitshift(uint64(words(first + 2)), 32);
        slot.min_cycles = words(first + 3);
        slot.max_cycles = words(first + 4);
        slot.task_switched_calls = words(first + 5);
        packet.(names{k}) = slot;
    end
    packet.type = frame(205);
    packet.status = frame(206);
    packet.sequence = frame(207);
    packet.crc = frame(208);
end
