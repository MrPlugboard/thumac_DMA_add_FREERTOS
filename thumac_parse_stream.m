function result = thumac_parse_stream(raw)
%THUMAC_PARSE_STREAM Parse mixed IMU/UWB/diagnostic bytes in any order.
%   RESULT = THUMAC_PARSE_STREAM(RAW) accepts a uint8 vector captured from
%   UART. A bad frame is skipped one byte at a time so the next valid frame
%   can be found. A partial frame at the end is reported separately.

    raw = uint8(raw(:));
    n = numel(raw);
    stats = struct('imu_packet_num', 0, 'uwb_packet_num', 0, ...
        'diag_packet_num', 0, 'profile_packet_num', 0, ...
        'imu_msg_id', [], 'uwb_msg_id', [], 'diag_msg_id', [], ...
        'profile_msg_id', [], ...
        'crc_errors', 0, ...
        'invalid_length', 0, 'invalid_type', 0, ...
        'discarded_bytes', 0, 'incomplete_tail_bytes', 0);
    imu = cell(0, 1);
    uwb = cell(0, 1);
    diag = cell(0, 1);
    profile = cell(0, 1);
    imuFrameEndBytes = zeros(0, 1);
    uwbFrameEndBytes = zeros(0, 1);
    diagFrameEndBytes = zeros(0, 1);
    profileFrameEndBytes = zeros(0, 1);
    pos = 1;
    while pos <= n
        if pos + 1 > n || raw(pos) ~= 235 || raw(pos + 1) ~= 144
            stats.discarded_bytes = stats.discarded_bytes + 1;
            pos = pos + 1;
            continue;
        end
        if pos + 3 > n
            stats.incomplete_tail_bytes = n - pos + 1;
            break;
        end

        payloadLength = double(raw(pos + 2)) + 256 * double(raw(pos + 3));
        if payloadLength == 18
            frameLength = 22;
            expectedType = 55; % 0x37, IMU
        elseif payloadLength == 540
            frameLength = 544;
            expectedType = 50; % 0x32, UWB
        elseif payloadLength == 88
            frameLength = 92;
            expectedType = 56; % 0x38, diagnostics v1
        elseif payloadLength == 120
            frameLength = 124;
            expectedType = 56; % 0x38, diagnostics v2
        elseif payloadLength == 204
            frameLength = 208;
            expectedType = 57; % 0x39, timing profile v1
        elseif payloadLength == 132
            frameLength = 136;
            expectedType = 57; % 0x39, task CPU timing v2
        elseif payloadLength == 140
            frameLength = 144;
            expectedType = 57; % 0x39, task CPU timing with Idle v3/v4
        else
            stats.invalid_length = stats.invalid_length + 1;
            stats.discarded_bytes = stats.discarded_bytes + 1;
            pos = pos + 1;
            continue;
        end
        if pos + frameLength - 1 > n
            stats.incomplete_tail_bytes = n - pos + 1;
            break;
        end

        frame = raw(pos:pos + frameLength - 1);
        if frame(end - 3) ~= expectedType
            stats.invalid_type = stats.invalid_type + 1;
            stats.discarded_bytes = stats.discarded_bytes + 1;
            pos = pos + 1;
            continue;
        end
        checksum = uint8(mod(sum(double(frame(3:end - 1))), 256));
        if frame(end) ~= checksum
            stats.crc_errors = stats.crc_errors + 1;
            stats.discarded_bytes = stats.discarded_bytes + 1;
            pos = pos + 1;
            continue;
        end

        if payloadLength == 18
            [stats, packet] = IMU_parse(frame, stats);
            imu{end + 1, 1} = packet;
            imuFrameEndBytes(end + 1, 1) = pos + frameLength - 1;
        elseif payloadLength == 540
            [stats, packet] = UWB_parse(frame, stats);
            uwb{end + 1, 1} = packet;
            uwbFrameEndBytes(end + 1, 1) = pos + frameLength - 1;
        elseif payloadLength == 88 || payloadLength == 120
            packet = thumac_diag_parse(frame);
            stats.diag_packet_num = stats.diag_packet_num + 1;
            stats.diag_msg_id(end + 1, 1) = double(packet.sequence);
            diag{end + 1, 1} = packet;
            diagFrameEndBytes(end + 1, 1) = pos + frameLength - 1;
        else
            packet = thumac_profile_parse(frame);
            stats.profile_packet_num = stats.profile_packet_num + 1;
            stats.profile_msg_id(end + 1, 1) = double(packet.sequence);
            profile{end + 1, 1} = packet;
            profileFrameEndBytes(end + 1, 1) = pos + frameLength - 1;
        end
        pos = pos + frameLength;
    end

    if isempty(imu), result.imu = struct([]);
    else, result.imu = vertcat(imu{:}); end
    if isempty(uwb), result.uwb = struct([]);
    else, result.uwb = vertcat(uwb{:}); end
    if isempty(diag), result.diag = struct([]);
    else, result.diag = vertcat(diag{:}); end
    if isempty(profile), result.profile = struct([]);
    else, result.profile = vertcat(profile{:}); end
    [stats.imu_missing_estimate, stats.imu_duplicate_ids, stats.imu_large_jumps] = ...
        sequence_stats(stats.imu_msg_id, 256);
    [stats.uwb_missing_estimate, stats.uwb_duplicate_ids, stats.uwb_large_jumps] = ...
        sequence_stats(stats.uwb_msg_id, 256);
    [stats.diag_missing_estimate, stats.diag_duplicate_ids, stats.diag_large_jumps] = ...
        sequence_stats(stats.diag_msg_id, 256);
    [stats.profile_missing_estimate, stats.profile_duplicate_ids, stats.profile_large_jumps] = ...
        sequence_stats(stats.profile_msg_id, 256);
    uwbIds = double(stats.uwb_msg_id(:));
    stats.uwb_reset_candidates = sum(uwbIds(2:end) == 1 & ...
        uwbIds(1:end - 1) ~= 0);
    result.stats = stats;
    result.raw_byte_count = n;
    result.imu_frame_end_bytes = imuFrameEndBytes;
    result.uwb_frame_end_bytes = uwbFrameEndBytes;
    result.diag_frame_end_bytes = diagFrameEndBytes;
    result.profile_frame_end_bytes = profileFrameEndBytes;
    result.both_streams_present = stats.imu_packet_num > 0 && stats.uwb_packet_num > 0;
end

function [missing, duplicates, largeJumps] = sequence_stats(ids, modulus)
    if numel(ids) < 2
        missing = 0;
        duplicates = 0;
        largeJumps = 0;
        return;
    end
    steps = mod(diff(double(ids(:))), modulus);
    duplicates = sum(steps == 0);
    ordinaryGaps = steps(steps > 1 & steps < modulus / 2);
    missing = sum(ordinaryGaps - 1);
    largeJumps = sum(steps >= modulus / 2);
end
