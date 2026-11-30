function [stats, packet] = IMU_parse(frame, stats)
%IMU_PARSE Decode one complete 22-byte THUMAC IMU frame.
%   [STATS, PACKET] = IMU_PARSE(FRAME, STATS) retains the original API.

    if nargin < 2
        stats = struct();
    end
    frame = uint8(frame(:));
    if numel(frame) ~= 22 || ~isequal(frame(1:4), uint8([235; 144; 18; 0])) ...
            || frame(19) ~= 55
        error('THUMAC:IMUFrame', 'Invalid IMU header, length, or type.');
    end
    if frame(22) ~= uint8(mod(sum(double(frame(3:21))), 256))
        error('THUMAC:IMUChecksum', 'Invalid IMU checksum.');
    end

    packet.head1 = frame(1);
    packet.head2 = frame(2);
    packet.length = uint16(18);
    packet.raw_imu_stamp = read_u16(frame(5:6));
    packet.raw_gyr_x = read_i16(frame(7:8));
    packet.raw_gyr_y = read_i16(frame(9:10));
    packet.raw_gyr_z = read_i16(frame(11:12));
    packet.raw_acc_x = read_i16(frame(13:14));
    packet.raw_acc_y = read_i16(frame(15:16));
    packet.raw_acc_z = read_i16(frame(17:18));
    packet.type = frame(19);
    packet.status = frame(20);
    packet.msg_id = frame(21);
    packet.crc = frame(22);

    if ~isfield(stats, 'imu_packet_num'), stats.imu_packet_num = 0; end
    if ~isfield(stats, 'imu_msg_id'), stats.imu_msg_id = []; end
    stats.imu_packet_num = stats.imu_packet_num + 1;
    stats.imu_msg_id(end + 1, 1) = double(packet.msg_id);
end

function value = read_u16(bytes)
    value = bitor(uint16(bytes(1)), bitshift(uint16(bytes(2)), 8));
end

function value = read_i16(bytes)
    value = typecast(read_u16(bytes), 'int16');
end
