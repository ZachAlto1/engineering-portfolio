function cal = adxl_calibrate(logfile, outfile)
%ADXL_CALIBRATE  Six-position tumble calibration of the ADXL375 from a logger file.
%
%   cal = adxl_calibrate('FLT000.CSV')                 % saves adxl_cal.mat
%   cal = adxl_calibrate('FLT000.CSV', 'my_cal.mat')
%
%   Procedure (Section 1.f, bench test B4 of the plan): fix the avionics sled
%   to a small rectangular block, power the logger, then rest the block on a
%   level table on each of its six faces for at least 10 s, without touching it.
%   Order does not matter. The script finds the still periods by itself.
%
%   For each axis i, with m+ and m- the mean counts when that axis points
%   up and down (reading +1 g and -1 g):
%       offset_i = (m+ + m-)/2              [counts]
%       scale_i  = 2 / (m+ - m-)            [g per count]
%   and calibrated acceleration is  a_i = (raw_i - offset_i) * scale_i  [g].
%
%   Checks against the ADXL375 datasheet: scale 44-54 mg/LSB, 0 g offset
%   within +/-6 g. A result outside those limits means a bad recording or a
%   bad sensor: do not fly on it.

if nargin < 2, outfile = 'adxl_cal.mat'; end
L = read_g80_log(logfile);
fs = 1 / median(diff(L.t));
raw = L.raw;
ok = bitand(L.flags, 2) == 0;              % drop samples with accelerometer read errors

% --- find still periods: every axis' 0.5 s moving std below 5 counts (sensor noise is about 1.5-2 counts rms) ---
w = max(3, round(0.5 * fs));
still = ok;
for i = 1:3
    still = still & (movstd_local(raw(:, i), w) < 5);
end
runs = find_runs(still);
minlen = round(4 * fs);                    % at least 4 s of still data
trim = round(0.5 * fs);                    % ignore 0.5 s at each end of a still period
seg = [];
for k = 1:size(runs, 1)
    a = runs(k, 1) + trim;  b = runs(k, 2) - trim;
    if b - a + 1 >= minlen - 2 * trim
        seg(end+1, :) = [a b]; %#ok<AGROW>
    end
end
if isempty(seg)
    error('adxl_calibrate: no still periods of 4 s or more found in %s', logfile);
end

% --- classify each still period by the axis that points up or down ---
means = zeros(size(seg, 1), 3);
cls = zeros(size(seg, 1), 1);              % 1..6 = +x -x +y -y +z -z
for k = 1:size(seg, 1)
    m = mean(raw(seg(k, 1):seg(k, 2), :), 1);
    means(k, :) = m;
    % remove a rough offset guess (median of all still means) before classifying
end
rough = median(means, 1);
for k = 1:size(seg, 1)
    d = means(k, :) - rough;
    [~, i] = max(abs(d));
    cls(k) = 2 * i - (d(i) > 0);
end
names = {'+X', '-X', '+Y', '-Y', '+Z', '-Z'};
mpos = zeros(1, 3); mneg = zeros(1, 3);
for c = 1:6
    idx = find(cls == c);
    if isempty(idx)
        error('adxl_calibrate: no still period found with %s pointing up. Record all six faces.', names{c});
    end
    len = seg(idx, 2) - seg(idx, 1);
    [~, j] = max(len);                     % use the longest still period for that face
    k = idx(j);
    i = ceil(c / 2);
    if mod(c, 2) == 1, mpos(i) = means(k, i); else, mneg(i) = means(k, i); end
end

cal.offset_counts     = (mpos + mneg) / 2;
cal.scale_g_per_count = 2 ./ (mpos - mneg);
cal.source_file       = logfile;
cal.created           = datestr(now, 'yyyy-mm-dd HH:MM');
cal.n_still_periods   = size(seg, 1);

% --- report and sanity checks ---
fprintf('\nADXL375 six-position calibration from %s (%d still periods)\n', logfile, size(seg, 1));
fprintf('  axis   +1g mean   -1g mean   offset [counts]  offset [g]  scale [mg/LSB]\n');
ax = 'XYZ';
good = true;
for i = 1:3
    off_g = cal.offset_counts(i) * cal.scale_g_per_count(i);
    fprintf('   %c   %9.2f  %9.2f   %10.2f      %7.3f     %7.2f\n', ax(i), mpos(i), mneg(i), ...
            cal.offset_counts(i), off_g, 1000 * cal.scale_g_per_count(i));
    if cal.scale_g_per_count(i) < 0.044 || cal.scale_g_per_count(i) > 0.054
        fprintf('   ** %c scale outside the datasheet 44-54 mg/LSB range\n', ax(i)); good = false;
    end
    if abs(off_g) > 6
        fprintf('   ** %c offset outside the datasheet +/-6 g range\n', ax(i)); good = false;
    end
end
% check: every still period should now read 1.00 g in magnitude
mag = zeros(size(seg, 1), 1);
for k = 1:size(seg, 1)
    mag(k) = norm((means(k, :) - cal.offset_counts) .* cal.scale_g_per_count);
end
fprintf('  |a| of each still period after calibration: %s g\n', sprintf('%.3f ', mag));
if any(abs(mag - 1) > 0.05)
    fprintf('   ** a still period is more than 0.05 g from 1 g: block moved or was not level\n');
    good = false;
end
cal.passed = good;
if good
    fprintf('  PASS. Saved to %s\n\n', outfile);
else
    fprintf('  FAIL. Saved to %s for inspection; repeat the tumble before flying.\n\n', outfile);
end
save(outfile, 'cal', '-v7');
end

% ------------------------------------------------------------------------
function s = movstd_local(x, w)
% centred moving standard deviation (window w samples), no toolboxes needed
x = x(:);
k = ones(w, 1) / w;
m1 = conv(x, k, 'same');
m2 = conv(x .^ 2, k, 'same');
s = sqrt(max(m2 - m1 .^ 2, 0));
h = floor(w / 2);                          % edges are not full windows
s(1:h) = inf;  s(end-h+1:end) = inf;
end

function r = find_runs(mask)
% start and end indices of runs of true values
mask = mask(:);
d = diff([false; mask; false]);
r = [find(d == 1), find(d == -1) - 1];
end
