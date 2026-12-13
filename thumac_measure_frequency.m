function frequency = thumac_measure_frequency(result, durationSeconds, chunkEndBytes, chunkEndTimesSeconds, slotUs)
%THUMAC_MEASURE_FREQUENCY Measure valid UART frames per actual capture time.
%   With chunk offsets/times, also count frames in complete one-second bins.
%   A file without timing metadata supports only the overall average rate.

    if nargin < 3, chunkEndBytes = []; end
    if nargin < 4, chunkEndTimesSeconds = []; end
    if nargin < 5, slotUs = 2500; end
    validateattributes(slotUs, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
    if ~isscalar(durationSeconds) || ~isnumeric(durationSeconds) || ...
            ~isfinite(durationSeconds) || durationSeconds <= 0
        error('THUMAC:Duration', 'Capture duration must be positive seconds.');
    end
    chunkEndBytes = double(chunkEndBytes(:));
    chunkEndTimesSeconds = double(chunkEndTimesSeconds(:));
    if numel(chunkEndBytes) ~= numel(chunkEndTimesSeconds) || ...
            any(diff(chunkEndBytes) <= 0) || any(diff(chunkEndTimesSeconds) < 0) || ...
            any(chunkEndTimesSeconds < 0) || any(chunkEndTimesSeconds > durationSeconds)
        error('THUMAC:Timing', 'Invalid capture chunk timing metadata.');
    end
    if ~isempty(chunkEndBytes) && chunkEndBytes(end) ~= result.raw_byte_count
        error('THUMAC:Timing', 'Capture chunk offsets do not match raw data.');
    end

    frequency.capture_duration_seconds = double(durationSeconds);
    frequency.imu = stream_frequency(result.imu_frame_end_bytes, 100, ...
        durationSeconds, chunkEndBytes, chunkEndTimesSeconds);
    frequency.uwb = stream_frequency(result.uwb_frame_end_bytes, 1e6 / (16 * slotUs), ...
        durationSeconds, chunkEndBytes, chunkEndTimesSeconds);
end

function stream = stream_frequency(frameEndBytes, targetHz, durationSeconds, chunkEndBytes, chunkEndTimesSeconds)
    stream.target_hz = targetHz;
    stream.valid_frames = numel(frameEndBytes);
    stream.average_hz = stream.valid_frames / durationSeconds;
    stream.target_percent = 100 * stream.average_hz / targetHz;
    stream.frame_times_seconds = zeros(0, 1);
    stream.per_second_counts = zeros(0, 1);

    if isempty(chunkEndBytes), return; end
    frameEndBytes = double(frameEndBytes(:));
    frameTimes = zeros(numel(frameEndBytes), 1);
    chunk = 1;
    for k = 1:numel(frameEndBytes)
        while chunk < numel(chunkEndBytes) && chunkEndBytes(chunk) < frameEndBytes(k)
            chunk = chunk + 1;
        end
        frameTimes(k) = chunkEndTimesSeconds(chunk);
    end
    stream.frame_times_seconds = frameTimes;

    fullSeconds = floor(durationSeconds);
    if fullSeconds > 0
        % Keep only complete one-second windows; the final partial second
        % contributes to the overall rate but not this per-second summary.
        stream.per_second_counts = histcounts(frameTimes, 0:fullSeconds)';
    end
end
