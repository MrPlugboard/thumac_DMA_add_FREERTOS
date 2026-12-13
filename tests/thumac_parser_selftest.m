function thumac_parser_selftest()
%THUMAC_PARSER_SELFTEST Check mixed-frame parsing without hardware.

    addpath(fileparts(fileparts(mfilename('fullpath'))));

    imu = zeros(22, 1, 'uint8');
    imu(1:4) = uint8([235; 144; 18; 0]);
    imu(5:6) = uint8([52; 18]);           % timestamp 0x1234
    imu(7:8) = uint8([133; 255]);         % gyro X = -123
    imu(17:18) = uint8([232; 3]);         % acc Z = 1000
    imu(19:21) = uint8([55; 1; 255]);
    imu(22) = uint8(mod(sum(double(imu(3:21))), 256));
    imuAfterWrap = imu;
    imuAfterWrap(21) = 0;
    imuAfterWrap(22) = uint8(mod(sum(double(imuAfterWrap(3:21))), 256));

    uwb = zeros(544, 1, 'uint8');
    uwb(1:4) = uint8([235; 144; 28; 2]);
    uwb(5:8) = uint8([120; 86; 52; 18]); % device 0x12345678
    uwb(9:12) = uint8([1; 2; 5; 0]);
    uwb(13:16) = uint8([235; 144; 18; 0]); % header-like payload
    uwb(29:30) = uint8([210; 4]);         % distance = 1234 cm
    uwb(31:32) = uint8([226; 255]);       % AoA = -30
    uwb(541:543) = uint8([50; 1; 10]);
    uwb(544) = uint8(mod(sum(double(uwb(3:543))), 256));

    damaged = uwb;
    damaged(544) = bitxor(damaged(544), uint8(1));
    diag = zeros(92, 1, 'uint8');
    diag(1:4) = uint8([235; 144; 88; 0]);
    diag(5:8) = uint8([1; 0; 0; 0]); % format version
    diag(9:12) = uint8([0; 4; 0; 0]); % uptime: 1024 ticks
    diag(29:32) = uint8([2; 0; 0; 0]); % timer TX failures
    diag(89:91) = uint8([56; 1; 7]);
    diag(92) = uint8(mod(sum(double(diag(3:91))), 256));
    diag2 = zeros(124, 1, 'uint8');
    diag2(1:4) = uint8([235; 144; 120; 0]);
    diag2(5:8) = uint8([2; 0; 0; 0]); % format version
    diag2(89:92) = uint8([160; 0; 0; 0]); % max entry late: 10 us at 16 MHz
    diag2(93:96) = uint8([32; 0; 0; 0]); % failed entry late: 2 us
    diag2(113:116) = uint8([1; 0; 0; 0]); % A1 failed
    diag2(117:120) = uint8([128; 62; 0; 0]); % 16000 ticks/ms
    diag2(121:123) = uint8([56; 1; 8]);
    diag2(124) = uint8(mod(sum(double(diag2(3:123))), 256));
    profile = zeros(208, 1, 'uint8');
    profile(1:4) = uint8([235; 144; 204; 0]);
    profile(5:8) = uint8([1; 0; 0; 0]); % timing format version
    profile(13:16) = uint8([1; 0; 0; 0]); % UWB init: one call
    profile(21:24) = uint8([1; 0; 0; 0]); % total high word, tests uint64
    profile(37:40) = uint8([2; 0; 0; 0]); % AoA: two calls
    profile(41:44) = uint8([0; 25; 0; 0]); % AoA total: 6400 cycles
    profile(49:52) = uint8([128; 12; 0; 0]); % AoA min: 3200 cycles
    profile(53:56) = uint8([128; 12; 0; 0]); % AoA max: 3200 cycles
    profile(57:60) = uint8([1; 0; 0; 0]); % one call had a task switch
    profile(205:207) = uint8([57; 1; 9]);
    profile(208) = uint8(mod(sum(double(profile(3:207))), 256));
    profile2 = zeros(136, 1, 'uint8');
    profile2(1:4) = uint8([235; 144; 132; 0]);
    profile2(5:8) = uint8([2; 0; 0; 0]); % task CPU time format
    profile2(37:40) = uint8([2; 0; 0; 0]); % AoA: two calls
    profile2(41:44) = uint8([0; 20; 0; 0]); % AoA scheduled total: 5120 cycles
    profile2(133:135) = uint8([57; 1; 10]);
    profile2(136) = uint8(mod(sum(double(profile2(3:135))), 256));
    profile2b = profile2;
    profile2b(9:12) = uint8([0; 4; 0; 0]); % one second later
    profile2b(37:40) = uint8([3; 0; 0; 0]); % one AoA call
    profile2b(41:44) = uint8([0; 45; 0; 0]); % +6400 cycles = 100 us
    profile2b(135) = 11;
    profile2b(136) = uint8(mod(sum(double(profile2b(3:135))), 256));
    profile2c = profile2b;
    profile2c(9:12) = uint8([0; 8; 0; 0]); % another second
    profile2c(37:40) = uint8([6; 0; 0; 0]); % three AoA calls
    profile2c(41:44) = uint8([128; 82; 0; 0]); % +9600 cycles = 3 * 50 us
    profile2c(135) = 12;
    profile2c(136) = uint8(mod(sum(double(profile2c(3:135))), 256));
    raw = [uint8([0; 17; 34]); imu; diag; diag2; profile; ...
        profile2; profile2b; profile2c; damaged; imuAfterWrap; uwb; ...
        uint8([235; 144; 18; 0; 9])];
    result = thumac_parse_stream(raw);
    s = result.stats;
    assert(s.imu_packet_num == 2 && s.uwb_packet_num == 1 && ...
        s.diag_packet_num == 2 && s.profile_packet_num == 4);
    assert(s.crc_errors == 1 && s.incomplete_tail_bytes == 5);
    assert(s.imu_missing_estimate == 0 && s.imu_large_jumps == 0);
    assert(result.both_streams_present);
    assert(result.imu(1).raw_imu_stamp == 4660);
    assert(result.imu(1).raw_gyr_x == -123);
    assert(result.imu(1).raw_acc_z == 1000);
    assert(result.uwb(1).dev_id == hex2dec('12345678'));
    assert(result.uwb(1).pair_meass(1).dist == 1234);
    assert(result.uwb(1).pair_meass(1).aoa == -30);
    assert(result.diag(1).uptime_ticks == 1024);
    assert(result.diag(1).timer_tx_failures == 2);
    assert(result.diag(1).sequence == 7);
    assert(result.diag(2).version == 2);
    assert(result.diag(2).max_timer0_entry_late_ticks == 160);
    assert(result.diag(2).max_failed_entry_late_ticks == 32);
    assert(result.diag(2).failed_tx_stage_mask == 1);
    assert(result.diag(2).timer_ticks_per_ms == 16000);
    diag3 = zeros(172, 1, 'uint8');
    diag3(1:4) = uint8([235; 144; 168; 0]);
    diag3(5) = 3;
    diag3(121:124) = uint8([11; 0; 0; 0]); % local ID
    diag3(125:128) = uint8([8; 0; 0; 0]); % reference ID
    diag3(145:148) = uint8([19; 0; 0; 0]); % slots rejected by sync error gate
    diag3(165:168) = uint8([72; 0; 0; 0]); % peak sync error in us
    diag3(169:171) = uint8([56; 1; 9]);
    diag3(172) = uint8(mod(sum(double(diag3(3:171))), 256));
    diag4 = zeros(280, 1, 'uint8');
    diag4(1:4) = uint8([235; 144; 20; 1]); % payload 276 bytes
    diag4(5:168) = diag3(5:168);
    diag4(5) = 4;
    diag4(169:172) = uint8([3; 0; 0; 0]); % write data failures
    diag4(185:188) = uint8([7; 0; 0; 0]); % start command failures
    diag4(189:192) = uint8([2; 0; 0; 0]); % HPDWARN
    diag4(193:196) = uint8([5; 0; 0; 0]); % TXERR
    diag4(197:200) = uint8([120; 86; 52; 18]); % SYS_STATUS_LO
    diag4(201:204) = uint8([0; 0; 13; 0]); % SYS_STATE_LO
    diag4(205) = 10; % accepted lead samples
    diag4(229) = 42; % accepted max command lead
    diag4(241) = 7; % rejected lead samples
    diag4(261:264) = uint8([254; 255; 255; 255]); % rejected min command lead: -2 ticks
    diag4(277:279) = uint8([56; 1; 10]);
    diag4(280) = uint8(mod(sum(double(diag4(3:279))), 256));
    diag5 = zeros(408, 1, 'uint8');
    diag5(1:4) = uint8([235; 144; 148; 1]); % payload 404 bytes
    diag5(5:276) = diag4(5:276);
    diag5(5) = 5;
    diag5(277) = 64; % accepted timer-to-task average
    diag5(281) = 128; % accepted timer-to-task maximum
    diag5(373) = 192; % rejected write-data average
    diag5(397:400) = uint8([0; 1; 0; 0]); % rejected timer-to-start average
    diag5(405:407) = uint8([56; 1; 11]);
    diag5(408) = uint8(mod(sum(double(diag5(3:407))), 256));
    diag6 = zeros(472, 1, 'uint8');
    diag6(1:4) = uint8([235; 144; 212; 1]); % payload 468 bytes
    diag6(5:404) = diag5(5:404);
    diag6(5) = 6;
    diag6(405) = 64; % accepted clock read average
    diag6(445) = 128; % rejected timer adjustment average
    diag6(469:471) = uint8([56; 1; 12]);
    diag6(472) = uint8(mod(sum(double(diag6(3:471))), 256));
    diag7 = zeros(496, 1, 'uint8');
    diag7(1:4) = uint8([235; 144; 236; 1]); % payload 492 bytes
    diag7(5:468) = diag6(5:468);
    diag7(5) = 7;
    diag7(469:472) = uint8([212; 255; 255; 255]); % -44 ppm
    diag7(473:4:489) = uint8([3; 71; 22; 86; 2]);
    diag7(493:495) = uint8([56; 1; 13]);
    diag7(496) = uint8(mod(sum(double(diag7(3:495))), 256));
    mixedDiag = thumac_parse_stream([diag; diag2; diag3; diag4; diag5; diag6; diag7]);
    assert(isequal(double([mixedDiag.diag.version]), [1 2 3 4 5 6 7]));
    assert(mixedDiag.diag(3).device_id == 11 && mixedDiag.diag(3).tdma_ref_id == 8);
    assert(mixedDiag.diag(3).tdma_tx_unlocked == 19);
    assert(mixedDiag.diag(3).tdma_max_sync_error_us == 72);
    assert(mixedDiag.diag(3).tx_accepted_samples == 0);
    tx = mixedDiag.diag(4);
    assert(tx.tx_write_data_fail == 3 && tx.tx_start_fail == 7);
    assert(tx.tx_hpdwarn == 2 && tx.tx_txerr == 5);
    assert(tx.tx_last_fail_status == hex2dec('12345678') && tx.tx_last_fail_state == hex2dec('D0000'));
    assert(tx.tx_accepted_samples == 10 && tx.tx_accepted_command_max == 42);
    assert(tx.tx_rejected_samples == 7 && tx.tx_rejected_command_min == -2);
    assert(tx.tx_accepted_cycles_dispatch_avg == 0);
    tx5 = mixedDiag.diag(5);
    assert(tx5.tx_accepted_cycles_dispatch_avg == 64 && tx5.tx_accepted_cycles_dispatch_max == 128);
    assert(tx5.tx_rejected_cycles_write_data_avg == 192 && tx5.tx_rejected_cycles_to_start_avg == 256);
    assert(tx5.tx_accepted_cycles_read_clock_avg == 0);
    tx6 = mixedDiag.diag(6);
    assert(tx6.tx_accepted_cycles_read_clock_avg == 64 && tx6.tx_rejected_cycles_adjust_timer_avg == 128);
    assert(tx6.reference_rate_updates == 0);
    tx7 = mixedDiag.diag(7);
    assert(tx7.reference_rate_ppm == -44 && tx7.reference_rate_updates == 3);
    assert(tx7.antenna1_rx_ok == 71 && tx7.antenna1_rx_error == 22);
    assert(tx7.antenna2_rx_ok == 86 && tx7.antenna2_rx_error == 2);

    assert(result.profile(1).version == 1 && result.profile(1).sequence == 9);
    assert(result.profile(1).uwb_init.total_cycles == uint64(2^32));
    assert(result.profile(1).aoa.calls == 2);
    assert(result.profile(1).aoa.total_cycles == 6400);
    assert(result.profile(1).aoa.task_switched_calls == 1);
    assert(result.profile(2).version == 2 && result.profile(2).sequence == 10);
    assert(result.profile(2).aoa.total_cycles == 5120);
    assert(result.profile(2).uwb_irq.calls == 0);
    profileWindow = thumac_profile_window(result.profile);
    assert(profileWindow.available && profileWindow.window_seconds == 2);
    assert(profileWindow.snapshot_count == 3);
    assert(profileWindow.slots.aoa.calls == 4);
    assert(profileWindow.slots.aoa.mean_us == 62.5);
    assert(isequal(profileWindow.slots.aoa.interval_mean_us, [100; 50]));
    assert(isnan(profileWindow.idle_percent));

    % v3 appends two little-endian words to the v2 profile data.
    profile3 = [profile2(1:132); uint8([0; 0; 0; 0; 1; 0; 0; 0]); profile2(133:end)];
    profile3([3, 5, 143]) = uint8([140; 3; 13]);
    profile3(end) = uint8(mod(sum(double(profile3(3:end - 1))), 256));
    profile3b = [profile2b(1:132); uint8([0; 72; 232; 1; 1; 0; 0; 0]); profile2b(133:end)];
    profile3b([3, 5, 143]) = uint8([140; 3; 14]);
    profile3b(end) = uint8(mod(sum(double(profile3b(3:end - 1))), 256));
    mixedProfiles = thumac_parse_stream([profile; profile2; profile3; profile3b]);
    assert(numel(mixedProfiles.profile) == 4);
    assert(mixedProfiles.profile(3).idle_total_cycles == uint64(2^32));
    idleWindow = thumac_profile_window(mixedProfiles.profile);
    assert(idleWindow.available && idleWindow.snapshot_count == 2);
    assert(idleWindow.window_seconds == 1 && idleWindow.idle_seconds == 0.5);
    assert(idleWindow.idle_percent == 50);

    profile4 = profile3;
    profile4([5, 143]) = uint8([4; 15]);
    profile4(end) = uint8(mod(sum(double(profile4(3:end - 1))), 256));
    profile4b = profile3b;
    profile4b([5, 143]) = uint8([4; 16]);
    profile4b(end) = uint8(mod(sum(double(profile4b(3:end - 1))), 256));
    mixedTdmaProfiles = thumac_parse_stream([profile3; profile3b; profile4; profile4b]);
    assert(mixedTdmaProfiles.profile(2).aoa.calls == 3);
    assert(mixedTdmaProfiles.profile(4).aoa.calls == 0);
    assert(mixedTdmaProfiles.profile(4).tdma_calc.calls == 3);
    tdmaWindow = thumac_profile_window(mixedTdmaProfiles.profile);
    assert(tdmaWindow.available && tdmaWindow.snapshot_count == 2);
    assert(tdmaWindow.slots.tdma_calc.calls == 1 && tdmaWindow.slots.tdma_calc.mean_us == 100);
    assert(tdmaWindow.idle_percent == 50);

    beforeWrap = result.profile(2);
    afterWrap = beforeWrap;
    beforeWrap.uptime_ticks = uint32(2^32 - 512);
    afterWrap.uptime_ticks = uint32(512);
    beforeWrap.aoa.calls = uint32(2^32 - 2);
    afterWrap.aoa.calls = uint32(1);
    beforeWrap.aoa.total_cycles = uint64(5000);
    afterWrap.aoa.total_cycles = uint64(14600);
    beforeWrap.aoa.task_switched_calls = uint32(2^32 - 1);
    afterWrap.aoa.task_switched_calls = uint32(0);
    wrappedProfileWindow = thumac_profile_window([beforeWrap; afterWrap]);
    assert(wrappedProfileWindow.available && wrappedProfileWindow.window_seconds == 1);
    assert(wrappedProfileWindow.slots.aoa.calls == 3);
    assert(wrappedProfileWindow.slots.aoa.mean_us == 50);
    assert(wrappedProfileWindow.slots.aoa.task_switched_calls == 1);
    assert(s.diag_missing_estimate == 0);
    assert(s.profile_missing_estimate == 0);
    assert(numel(result.imu_frame_end_bytes) == 2);
    assert(numel(result.uwb_frame_end_bytes) == 1);
    assert(numel(result.diag_frame_end_bytes) == 2);
    assert(numel(result.profile_frame_end_bytes) == 4);

    uwb255 = uwb;
    uwb255(543) = 255;
    uwb255(544) = uint8(mod(sum(double(uwb255(3:543))), 256));
    uwb0 = uwb255;
    uwb0(543) = 0;
    uwb0(544) = uint8(mod(sum(double(uwb0(3:543))), 256));
    uwb1 = uwb0;
    uwb1(543) = 1;
    uwb1(544) = uint8(mod(sum(double(uwb1(3:543))), 256));
    wrapped = thumac_parse_stream([uwb255; uwb0; uwb1]);
    assert(wrapped.stats.uwb_missing_estimate == 0 && ...
        wrapped.stats.uwb_large_jumps == 0 && ...
        wrapped.stats.uwb_reset_candidates == 0);

    % Exactly 100 IMU and 25 UWB valid frames in each of two seconds.
    synthetic = struct();
    synthetic.raw_byte_count = 250;
    synthetic.imu_frame_end_bytes = setdiff((1:250)', (5:5:250)');
    synthetic.uwb_frame_end_bytes = (5:5:250)';
    offsets = (1:250)';
    times = ((0:249)' + 0.5) / 125;
    frequency = thumac_measure_frequency(synthetic, 2, offsets, times);
    assert(frequency.imu.average_hz == 100);
    assert(frequency.uwb.average_hz == 25);
    assert(frequency.uwb.target_hz == 25);
    assert(isequal(frequency.imu.per_second_counts, [100; 100]));
    assert(isequal(frequency.uwb.per_second_counts, [25; 25]));
    untimed = thumac_measure_frequency(synthetic, 2);
    assert(isempty(untimed.imu.per_second_counts));

    % Across the signed-angle boundary, 179 and -179 differ by two degrees.
    report1 = result.uwb(1);
    report1.pair_meass(1).swarm_id = uint16(1);
    report1.pair_meass(1).dev_id = uint8(2);
    report1.pair_meass(1).dist = uint16(100);
    report1.pair_meass(1).aoa = int16(179);
    report2 = report1;
    report2.pair_meass(1).dist = uint16(300);
    report2.pair_meass(1).aoa = int16(-179);
    report3 = result.uwb(1);
    report3.pair_meass(1).swarm_id = uint16(1);
    report3.pair_meass(1).dev_id = uint8(3);
    report3.pair_meass(1).dist = uint16(200);
    report3.pair_meass(1).los_flag = uint8(129);
    report3.pair_meass(1).aoa = int16(0); % Zero degrees is valid.
    neighbors = thumac_neighbor_stats([report1; report2; report3]);
    assert(neighbors.online_count == 1 && neighbors.seen_count == 2);
    assert(~neighbors.peers(1).online && neighbors.peers(2).online);
    assert(abs(abs(neighbors.peers(1).angle_mean_deg) - 180) < 1e-10);
    assert(abs(neighbors.peers(1).angle_std_deg - sqrt(2)) < 1e-10);
    assert(neighbors.peers(1).distance_mean_m == 2);
    assert(neighbors.peers(2).angle_mean_deg == 0);
    receptionOnly = report3;
    receptionOnly.pair_meass(1).dist = uint16(0);
    receptionOnly.pair_meass(1).los_flag = uint8(128);
    mixed = thumac_neighbor_stats([report3; receptionOnly]);
    assert(mixed.online_count == 1 && mixed.seen_count == 1);
    assert(mixed.peers.sample_count == 2 && mixed.peers.range_count == 1);
    assert(mixed.peers.angle_count == 1 && mixed.peers.latest_angle_deg == 0);
    emptyReport = report3;
    [emptyReport.pair_meass.dev_id] = deal(uint8(0));
    noPeers = thumac_neighbor_stats(emptyReport);
    assert(noPeers.online_count == 0 && noPeers.seen_count == 0);
    % Sparse slot IDs must retain their row/column positions on the wire.
    ids = [2 3 7 8 11 15];
    stamps = zeros(16, 16, 'uint64');
    stamps(ids, ids) = uint64(reshape(1:36, 6, 6)) + bitshift(uint64(1), 39);
    rx = zeros(16, 1, 'uint64');
    rx(setdiff(ids, 8)) = uint64(101:105);
    full = matrix_test_frame(stamps, rx, 255);
    weak = stamps;
    weak(15, :) = 0;
    weak(2, 7) = 0;
    rx(15) = 0;
    partial = matrix_test_frame(weak, rx, 0);
    replay = thumac_parse_stream([uwb; full; partial; full(1:32)]);
    assert(replay.stats.uwb_packet_num == 1 && replay.stats.matrix_packet_num == 2);
    assert(replay.stats.incomplete_tail_bytes == 32);
    assert(replay.stats.matrix_missing_estimate == 0);
    assert(isequal(replay.matrix(1).stamps, stamps));
    assert(isequal(replay.matrix(2).local_rx, rx));
    q = thumac_matrix_quality(replay.matrix, ids, 6);
    assert(q.expected_nodes_observed && q.complete_frame_count == 1);
    assert(q.local_rx_count(end) == 1 && q.local_tx_count == 2);
    assert(q.link_when_observed_percent(1, 3) == 50);
    assert(q.link_when_observed_percent(end, 1) == 100);
    assert(q.link_all_frames_percent(end, 1) == 50);
    assert(~q.all_sampled_frames_complete);
    q = thumac_matrix_quality(replay.matrix(1), [], 6);
    assert(isequal(q.observed_ids, ids) && q.all_sampled_frames_complete);
    q = thumac_matrix_quality(replay.matrix(1), [2 3 7 8 11 16], 6);
    assert(~q.expected_nodes_observed && ~q.all_sampled_frames_complete);
    broken = full;
    broken(end) = bitxor(broken(end), uint8(1));
    recovered = thumac_parse_stream([broken; partial]);
    assert(recovered.stats.crc_errors == 1 && recovered.stats.matrix_packet_num == 1);

    fprintf('THUMAC parser self-test passed.\n');
end

function frame = matrix_test_frame(stamps, rx, sequence)
    n = numel(rx);
    len = 16 + 8 * n * (n + 1);
    rows = stamps.';
    values = [rows(:); rx(:)];
    frame = [uint8([235; 144; mod(len, 256); floor(len / 256)]); ...
        typecast(NaN, 'uint8').'; uint8([1; 8; 0; n]); ...
        typecast(values, 'uint8'); uint8([60; 0; sequence; 0])];
    frame(end) = uint8(mod(sum(double(frame(3:end-1))), 256));
end
