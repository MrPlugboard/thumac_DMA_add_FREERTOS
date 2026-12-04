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
    mixedPpsProfiles = thumac_parse_stream([profile3; profile3b; profile4; profile4b]);
    assert(mixedPpsProfiles.profile(2).aoa.calls == 3);
    assert(mixedPpsProfiles.profile(4).aoa.calls == 0);
    assert(mixedPpsProfiles.profile(4).pps_calc.calls == 3);
    ppsWindow = thumac_profile_window(mixedPpsProfiles.profile);
    assert(ppsWindow.available && ppsWindow.snapshot_count == 2);
    assert(ppsWindow.slots.pps_calc.calls == 1 && ppsWindow.slots.pps_calc.mean_us == 100);
    assert(ppsWindow.idle_percent == 50);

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
    report3.pair_meass(1).aoa = int16(0); % Zero degrees is valid.
    neighbors = thumac_neighbor_stats([report1; report2; report3]);
    assert(neighbors.online_count == 1 && neighbors.seen_count == 2);
    assert(~neighbors.peers(1).online && neighbors.peers(2).online);
    assert(abs(abs(neighbors.peers(1).angle_mean_deg) - 180) < 1e-10);
    assert(abs(neighbors.peers(1).angle_std_deg - sqrt(2)) < 1e-10);
    assert(neighbors.peers(1).distance_mean_m == 2);
    assert(neighbors.peers(2).angle_mean_deg == 0);
    noPeers = thumac_neighbor_stats(result.uwb);
    assert(noPeers.online_count == 0 && noPeers.seen_count == 0);
    fprintf('THUMAC parser self-test passed.\n');
end
