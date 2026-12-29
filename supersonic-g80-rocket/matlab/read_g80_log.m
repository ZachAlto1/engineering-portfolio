function L = read_g80_log(logfile)
%READ_G80_LOG  Read a Supersonic G80 flight-logger CSV (firmware v1.x).
%
%   L = read_g80_log('FLT003.CSV')
%
%   Returns a struct with fields
%     t        time since the first sample [s] (32-bit micros() wrap removed)
%     raw      N x 3 accelerometer counts [ax ay az]
%     flags    N x 1 status flags (bit0 new baro, bit1 accel error, bit2 baro error)
%     p_Pa     N x 1 pressure [Pa] (held between new baro readings)
%     T_C      N x 1 barometer die temperature [deg C]
%     dropped  N x 1 running count of samples dropped by the logger
%     header   cell array of the '#' header lines written by the firmware
%     file     the file name
%
%   Works in MATLAB (R2016b or newer) and GNU Octave (6 or newer).

fid = fopen(logfile, 'r');
if fid < 0
    error('read_g80_log: cannot open %s', logfile);
end
cleaner = onCleanup(@() fclose(fid));

% --- header: '#' lines, then the column-name line ---
header = {};
colline = '';
while true
    ln = fgetl(fid);
    if ~ischar(ln)
        error('read_g80_log: %s ended before the column header line', logfile);
    end
    ln = strtrim(ln);
    if isempty(ln), continue; end
    if ln(1) == '#'
        header{end+1, 1} = ln; %#ok<AGROW>
        continue;
    end
    colline = ln;
    break;
end
expected = 't_us,ax_raw,ay_raw,az_raw,flags,p_Pa,T_C,dropped';
if ~strcmp(colline, expected)
    error('read_g80_log: unexpected column header "%s" (expected "%s")', colline, expected);
end

% --- data ---
C = textscan(fid, '%f %f %f %f %f %f %f %f', 'Delimiter', ',', ...
             'CollectOutput', false, 'ReturnOnError', true);
n = min(cellfun(@numel, C));               % a power cut can leave a partial last line
M = zeros(n, 8);
for k = 1:8
    M(:, k) = C{k}(1:n);
end
bad = any(isnan(M(:, 1:5)), 2);             % incomplete rows (time, accel or flags missing)
if any(bad)
    fprintf('read_g80_log: skipped %d incomplete row(s)\n', sum(bad));
end
M = M(~bad, :);
if size(M, 1) < 10
    error('read_g80_log: %s contains fewer than 10 data rows', logfile);
end

% --- time: undo the 32-bit microsecond counter wrap (every 71.6 minutes) ---
d = diff(M(:, 1));
d(d < 0) = d(d < 0) + 2^32;
L.t = [0; cumsum(d)] * 1e-6;

L.raw     = M(:, 2:4);
L.flags   = M(:, 5);
L.p_Pa    = M(:, 6);
L.T_C     = M(:, 7);
L.dropped = M(:, 8);
L.header  = header;
L.file    = logfile;
end
