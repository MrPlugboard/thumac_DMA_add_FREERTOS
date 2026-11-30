function [stats, packet] = UWB_parse(frame, stats)
%UWB_PARSE Decode one complete 544-byte THUMAC UWB report frame.
%   The 16-byte flex field can contain timestamps or dual-jump data. Both
%   the original bytes and a timestamp interpretation are returned.

    if nargin < 2
        stats = struct();
    end
    frame = uint8(frame(:));
    if numel(frame) ~= 544 || ~isequal(frame(1:4), uint8([235; 144; 28; 2])) ...
            || frame(541) ~= 50
        error('THUMAC:UWBFrame', 'Invalid UWB header, length, or type.');
    end
    if frame(544) ~= uint8(mod(sum(double(frame(3:543))), 256))
        error('THUMAC:UWBChecksum', 'Invalid UWB checksum.');
    end

    packet.head1 = frame(1);
    packet.head2 = frame(2);
    packet.length = uint16(540);
    packet.dev_id = read_u32(frame(5:8));
    pair = struct('swarm_id', uint16(0), 'dev_id', uint8(0), ...
        'los_flag', uint8(0), 'flex_raw', zeros(16, 1, 'uint8'), ...
        'stamps', zeros(2, 1, 'int64'), 'dist', uint16(0), ...
        'aoa', int16(0), 'pdoa1', int16(0), 'pdoa2', int16(0));
    packet.pair_meass = repmat(pair, 19, 1);
    for k = 1:19
        first = 9 + (k - 1) * 28;
        packet.pair_meass(k).swarm_id = read_u16(frame(first:first + 1));
        packet.pair_meass(k).dev_id = frame(first + 2);
        packet.pair_meass(k).los_flag = frame(first + 3);
        flex = frame(first + 4:first + 19);
        packet.pair_meass(k).flex_raw = flex;
        packet.pair_meass(k).stamps = [read_i64(flex(1:8)); read_i64(flex(9:16))];
        packet.pair_meass(k).dist = read_u16(frame(first + 20:first + 21));
        packet.pair_meass(k).aoa = read_i16(frame(first + 22:first + 23));
        packet.pair_meass(k).pdoa1 = read_i16(frame(first + 24:first + 25));
        packet.pair_meass(k).pdoa2 = read_i16(frame(first + 26:first + 27));
    end
    packet.type = frame(541);
    packet.status = frame(542);
    packet.msg_id = frame(543);
    packet.crc = frame(544);

    if ~isfield(stats, 'uwb_packet_num'), stats.uwb_packet_num = 0; end
    if ~isfield(stats, 'uwb_msg_id'), stats.uwb_msg_id = []; end
    stats.uwb_packet_num = stats.uwb_packet_num + 1;
    stats.uwb_msg_id(end + 1, 1) = double(packet.msg_id);
end

function value = read_u16(bytes)
    value = bitor(uint16(bytes(1)), bitshift(uint16(bytes(2)), 8));
end

function value = read_i16(bytes)
    value = typecast(read_u16(bytes), 'int16');
end

function value = read_u32(bytes)
    value = uint32(0);
    for k = 1:4
        value = bitor(value, bitshift(uint32(bytes(k)), 8 * (k - 1)));
    end
end

function value = read_i64(bytes)
    bits = uint64(0);
    for k = 1:8
        bits = bitor(bits, bitshift(uint64(bytes(k)), 8 * (k - 1)));
    end
    value = typecast(bits, 'int64');
end
