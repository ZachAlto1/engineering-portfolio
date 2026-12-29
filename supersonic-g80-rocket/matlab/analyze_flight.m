function R = analyze_flight(logfile, varargin)
%ANALYZE_FLIGHT  Turn a Supersonic G80 logger file into flight results.
%
%   R = analyze_flight('FLT003.CSV')
%   R = analyze_flight('FLT003.CSV', 'cal', 'adxl_cal.mat', ...
%                      'sim', 'or_nominal.csv', 'T_air_C', 24, 'rail_deg', 5)
%
%   Options (name, value):
%     'cal'       ADXL375 calibration from adxl_calibrate.m (default 'adxl_cal.mat'
%                 if that file exists). Without it the datasheet 49 mg/LSB is used
%                 and the axial offset is set from the pad reading; vmax can then
%                 be off by up to about 10 % (scale spec 44-54 mg/LSB).
%     'sim'       OpenRocket CSV to overlay (default: none). Either the
%                 or_nominal.csv shipped with the plan, or an OpenRocket export
%                 with Time, Altitude and Vertical velocity columns (tick
%                 "Include field descriptions").
%     'T_air_C'   air temperature at the pad, measured in the shade [deg C].
%                 Used for baro altitude and the speed of sound. Default: the
%                 barometer die temperature on the pad (can read high in the sun).
%     'rail_deg'  launch rail angle from vertical [deg], default 0.
%     'plots'     true/false, default true. PNGs are saved next to the log.
%     'show'      true/false, default true: show the figures on screen.
%
%   Method (see Section 1.f of the plan for the reasoning):
%     1. Accelerometer counts -> g with the calibration.
%     2. The pad period (12 s to 2 s before launch) gives the reference
%        pressure p0 and temperature; the rocket axis is the accelerometer
%        axis that changes most at ignition.
%     3. Launch = more than 5 g of change from the pad reading for 100 ms,
%        walked back to where the axial reading first left the pad value.
%     4. Vertical velocity v = integral of (a_axial - 1 g) from launch, valid
%        while the flight is near vertical (boost and early coast). vmax and
%        Mach come from this, not from the barometer.
%     5. Baro altitude h = (T0/0.0065)*(1-(p/p0)^0.190263), with T0 the pad
%        air temperature in kelvin. Baro data are ignored while the
%        accelerometer says Mach > 0.6 (shock waves near the vent holes give
%        false pressure). Apogee is the peak of the baro altitude.
%     6. Ejection = first jolt of more than 4 g change once the coast drag
%        has fallen below 2 g. Reported relative to apogee.
%
%   Works in MATLAB (R2016b or newer, no toolboxes) and GNU Octave 6+.

% ---------------- options ----------------
opt.cal = '';
opt.sim = '';
opt.T_air_C = NaN;
opt.rail_deg = 0;
opt.plots = true;
opt.show = true;
if exist('adxl_cal.mat', 'file') == 2, opt.cal = 'adxl_cal.mat'; end
for k = 1:2:numel(varargin)
    fn = fieldnames(opt);
    j = find(strcmpi(fn, varargin{k}));
    if isempty(j), error('analyze_flight: unknown option %s', varargin{k}); end
    opt.(fn{j}) = varargin{k + 1};
end

g0 = 9.80665;
L = read_g80_log(logfile);
t = L.t;
N = numel(t);
dt_nom = median(diff(t));
fs = 1 / dt_nom;

% ---------------- logger health ----------------
dts = diff(t);
H.n_samples = N;
H.duration_s = t(end);
H.rate_Hz = fs;
H.n_gaps = sum(dts > 1.5 * dt_nom);
H.max_gap_ms = 1000 * max(dts);
H.dropped = L.dropped(end);
H.accel_errors = sum(bitand(L.flags, 2) > 0);
H.baro_errors = sum(bitand(L.flags, 4) > 0);
H.saturated = sum(any(abs(L.raw) >= 4000, 2));   % +/-200 g is about +/-4080 counts

% ---------------- accelerometer calibration ----------------
if ~isempty(opt.cal)
    S = load(opt.cal);
    off = S.cal.offset_counts(:)';
    scl = S.cal.scale_g_per_count(:)';
    cal_note = sprintf('calibration %s', opt.cal);
    have_cal = true;
else
    off = [0 0 0];
    scl = 0.049 * [1 1 1];
    cal_note = 'NO calibration file: datasheet 49 mg/LSB, axial offset set from the pad';
    have_cal = false;
end
A = (L.raw - off) .* scl;                  % N x 3, in g (specific force)
A(bitand(L.flags, 2) > 0, :) = NaN;
A = fill_nan(A);

% ---------------- launch detection ----------------
% compare each sample with the average of the 2.5 s to 0.5 s before it, so a
% large uncalibrated offset or the 1 g of gravity cannot trigger it; the motor
% gives > 5 g of change for over 100 ms, handling knocks do not
amag = sqrt(sum(A .^ 2, 2));
nb1 = round(0.5 * fs); nb2 = round(2.5 * fs);
cs = [zeros(1, 3); cumsum(A, 1)];
dev = zeros(N, 1);
for k = nb2 + 1:N
    base = (cs(k - nb1 + 1, :) - cs(k - nb2 + 1, :)) / (nb2 - nb1);
    dev(k) = norm(A(k, :) - base);
end
hi = movmin_local(dev > 5, max(1, round(0.100 * fs)));
i_det = find(hi, 1, 'first');
if isempty(i_det)
    % bench test or pad abort: report logger health only
    fprintf('\n=== %s: no launch found (no 100 ms period with > 5 g change) ===\n', logfile);
    fprintf('Logger: %d samples, %.1f s (%.1f min), %.1f Hz, gaps: %d (max %.1f ms), dropped %d, accel err %d, baro err %d\n', ...
        H.n_samples, H.duration_s, H.duration_s / 60, H.rate_Hz, H.n_gaps, H.max_gap_ms, H.dropped, H.accel_errors, H.baro_errors);
    nb = bitand(L.flags, 1) > 0 & ~isnan(L.p_Pa);
    fprintf('Accel mean |a| %.3f g (%s); pressure %.0f to %.0f Pa; die temperature %.1f to %.1f C\n', ...
        mean(sqrt(sum(A .^ 2, 2))), cal_note, min(L.p_Pa(nb)), max(L.p_Pa(nb)), min(L.T_C(nb)), max(L.T_C(nb)));
    R.file = logfile; R.health = H; R.launch_found = false;
    return;
end
% pad window: 12 s to 2 s before detection
pad = t >= t(i_det) - 12 & t <= t(i_det) - 2;
if sum(pad) < round(2 * fs)
    pad = t <= t(i_det) - 0.5;             % short pad record: use all of it
    warning('analyze_flight: less than 10 s of pad data before launch; using %.1f s', sum(pad) / fs);
end
if sum(pad) < round(0.5 * fs)
    error('analyze_flight: not enough data before launch to find the rocket axis');
end
mpad = mean(A(pad, :), 1);
% rocket axis = the axis that changes most at motor ignition (works even when
% an uncalibrated offset is larger than gravity); +ve toward the nose
boost = t >= t(i_det) & t <= t(i_det) + 0.5;
dA = mean(A(boost, :), 1) - mpad;
[~, ax] = max(abs(dA));
sgn = sign(dA(ax));
axname = 'XYZ';
if have_cal
    tilt_deg = acosd(min(1, sgn * mpad(ax) / norm(mpad)));   % gravity vs rocket axis on the pad
else
    tilt_deg = NaN;                        % meaningless without offsets
end
if ~have_cal
    % force the pad reading along the axis to cos(rail angle) g
    A(:, ax) = A(:, ax) - (mpad(ax) - sgn * cosd(opt.rail_deg));
    mpad = mean(A(pad, :), 1);
end
fa = sgn * A(:, ax);                       % axial specific force [g], +ve = toward nose
pad_axial_g = mean(fa(pad));
pad_mag_g = norm(mpad);

% walk back from detection to where the axial reading left 1.2 g
i0 = i_det;
while i0 > 1 && fa(i0) > pad_axial_g + 0.3, i0 = i0 - 1; end
t0 = t(i0);
tf = t - t0;                               % flight time [s]

% ---------------- pad reference: pressure and temperature ----------------
newb = bitand(L.flags, 1) > 0 & ~isnan(L.p_Pa);
padb = newb & pad;
if sum(padb) < 10
    error('analyze_flight: fewer than 10 barometer readings on the pad');
end
p0 = mean(L.p_Pa(padb));
Tdie0 = mean(L.T_C(padb));
if isnan(opt.T_air_C)
    T0C = Tdie0; T_note = 'barometer die temperature on the pad';
else
    T0C = opt.T_air_C; T_note = 'measured air temperature (option T_air_C)';
end
T0K = T0C + 273.15;

% ---------------- accelerometer integration ----------------
aflight = (fa - cosd(opt.rail_deg)) * g0;  % net acceleration along the axis [m/s^2]
aflight(tf < 0) = 0;
v = cumtrapz_local(t, aflight);
h_acc = cumtrapz_local(t, v);
win = tf >= 0 & tf <= 10;                  % vmax happens during the boost
[vmax, i_vmax] = max(v .* win);
amax_g = max(fa(tf >= 0 & tf <= 5));
% end of powered acceleration: axial force first negative after 0.2 s
i_bo = find(tf > 0.2 & fa < 0, 1, 'first');
if isempty(i_bo), i_bo = i_vmax; end
% speed of sound at the vmax altitude (standard lapse from the pad temperature)
a_snd = @(h) sqrt(1.4 * 287.053 * (T0K - 0.0065 * h));
Mmax = vmax / a_snd(h_acc(i_vmax));
M_acc = v ./ a_snd(max(h_acc, 0));

% ---------------- barometric altitude ----------------
tb = t(newb); pb = L.p_Pa(newb);
pb = movmed_local(pb, 5);
pb = movavg_local(pb, 5);                  % 5 + 5 samples at 50 Hz = 0.1 s smoothing
hb = (T0K / 0.0065) * (1 - (pb / p0) .^ 0.190263);
tbf = tb - t0;
% lockout: from launch until the accelerometer Mach falls back below 0.6
Mb = interp1(t, M_acc, tb, 'linear', 0);
i_unlock = find(tbf > tf(i_vmax) & Mb < 0.6, 1, 'first');
if isempty(i_unlock), t_unlock = inf; else, t_unlock = tbf(i_unlock); end
valid = tbf < 0 | tbf >= t_unlock;
[apogee, j] = max(hb .* (valid & tbf > 0) - 1e9 * ~(valid & tbf > 0));
t_apo = tbf(j);

% ---------------- ejection and descent ----------------
% search only after coast drag has died away (|a| below 2 g for 0.25 s), so
% the high-drag transonic coast is not mistaken for the ejection jolt
calm = movmin_local(abs(fa) < 2, max(1, round(0.25 * fs)));
i_calm = find(calm & (1:N)' > i_vmax, 1, 'first');
if isempty(i_calm), i_calm = N; end
spike = movmin_local(dev > 4, 2);       % > 4 g change from the previous 2 s
j_ej = find(spike & (1:N)' > i_calm, 1, 'first');
if isempty(j_ej), t_ej = NaN; else, t_ej = tf(j_ej); end
j_land = find(tbf > t_apo & hb < 10, 1, 'first');
if isempty(j_land), t_land = NaN; t_end = tbf(end); else, t_land = tbf(j_land); t_end = t_land; end
t_ds = max([t_apo, t_ej] + [0 3]);         % 3 s after ejection, or apogee if no ejection
d = tbf >= t_ds & tbf <= t_end - 1 & hb > 30;
if sum(d) > 50
    c = polyfit(tbf(d), hb(d), 1);
    v_desc = -c(1);
else
    v_desc = NaN;
end

% ---------------- results ----------------
R.file = logfile;
R.launch_found = true;
R.calibration = cal_note;
R.health = H;
R.axis = sprintf('%c%c', char('+' * (sgn > 0) + '-' * (sgn < 0)), axname(ax));
R.pad_axial_g = pad_axial_g;
R.pad_total_g = pad_mag_g;
R.pad_tilt_deg = tilt_deg;
R.p0_Pa = p0;
R.T0_C = T0C;
R.T_source = T_note;
R.t_launch_s = t0;
R.apogee_m = apogee;
R.t_apogee_s = t_apo;
R.apogee_from_accel_m = interp1(tf, h_acc, t_apo);
R.vmax_mps = vmax;
R.t_vmax_s = tf(i_vmax);
R.Mach_max = Mmax;
R.max_axial_g = amax_g;
R.t_thrust_end_s = tf(i_bo);
R.t_ejection_s = t_ej;
R.ejection_minus_apogee_s = t_ej - t_apo;
R.descent_rate_mps = v_desc;
R.t_landing_s = t_land;
R.baro_lockout_until_s = t_unlock;

% ---------------- optional OpenRocket comparison ----------------
haveSim = false;
if ~isempty(opt.sim)
    Sim = read_sim(opt.sim);
    haveSim = true;
    R.sim_apogee_m = max(Sim.h);
    R.sim_vmax_mps = max(Sim.v);
end

% ---------------- print ----------------
fid = 1;
outtxt = [strip_ext(logfile) '_results.txt'];
for pass = 1:2
    if pass == 2, fid = fopen(outtxt, 'w'); end
    fprintf(fid, '\n=== Supersonic G80 flight analysis: %s ===\n', logfile);
    fprintf(fid, 'Accelerometer: %s\n', cal_note);
    fprintf(fid, 'Logger: %d samples, %.1f s, %.1f Hz, gaps>%.1f ms: %d (max %.1f ms), dropped %d, accel err %d, baro err %d, saturated %d\n', ...
        H.n_samples, H.duration_s, H.rate_Hz, 1500 * dt_nom, H.n_gaps, H.max_gap_ms, H.dropped, ...
        H.accel_errors, H.baro_errors, H.saturated);
    fprintf(fid, 'Rocket axis: %s (pad axial %.3f g, total %.3f g, tilt %.1f deg)\n', ...
        R.axis, pad_axial_g, pad_mag_g, tilt_deg);
    fprintf(fid, 'Pad: p0 = %.0f Pa, T0 = %.1f C (%s)\n', p0, T0C, T_note);
    fprintf(fid, 'Launch at log time %.3f s\n', t0);
    fprintf(fid, '\n  Apogee (baro)                 %8.1f m  (%.0f ft) at T+%.2f s\n', apogee, apogee / 0.3048, t_apo);
    fprintf(fid, '  Apogee (accel, cross-check)   %8.1f m\n', R.apogee_from_accel_m);
    fprintf(fid, '  Max velocity (accel)          %8.1f m/s at T+%.2f s\n', vmax, R.t_vmax_s);
    fprintf(fid, '  Max Mach                      %8.3f\n', Mmax);
    fprintf(fid, '  Max axial acceleration        %8.1f g\n', amax_g);
    fprintf(fid, '  Net thrust ends (drag > thrust) T+%.2f s\n', R.t_thrust_end_s);
    fprintf(fid, '  Ejection                      T+%.2f s  (%+.2f s relative to apogee)\n', t_ej, R.ejection_minus_apogee_s);
    fprintf(fid, '  Descent rate under chute      %8.2f m/s\n', v_desc);
    fprintf(fid, '  Landing (baro < 10 m)         T+%.1f s\n', t_land);
    fprintf(fid, '  Baro ignored until            T+%.2f s (Mach > 0.6)\n', t_unlock);
    if haveSim
        fprintf(fid, '\n  OpenRocket: apogee %.1f m (flight/sim %.3f), vmax %.1f m/s (flight/sim %.3f)\n', ...
            R.sim_apogee_m, apogee / R.sim_apogee_m, R.sim_vmax_mps, vmax / R.sim_vmax_mps);
    end
    fprintf(fid, '\n  Goals: 1 mile (1609.3 m) %s, Mach 1 %s\n', pf(apogee >= 1609.344), pf(Mmax >= 1));
    warnings_out(fid, H, have_cal, pad_mag_g, tilt_deg, opt);
    if pass == 2, fclose(fid); end
end
fprintf('Results written to %s\n', outtxt);

% ---------------- plots ----------------
if opt.plots
    base = strip_ext(logfile);
    if opt.show, vis = 'on'; else, vis = 'off'; end
    f1 = figure('Name', 'Altitude', 'Visible', vis);
    plot(tbf(valid), hb(valid), 'b.', 'MarkerSize', 4); hold on;
    plot(tbf(~valid), hb(~valid), '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 4);
    k = tf >= 0 & tf <= t_apo + 1;
    plot(tf(k), h_acc(k), 'r-', 'LineWidth', 1.5);
    leg = {'baro (used)', 'baro (ignored, Mach>0.6)', 'accel (double integral)'};
    if haveSim, plot(Sim.t, Sim.h, 'k--', 'LineWidth', 1); leg{end+1} = 'OpenRocket'; end
    plot(t_apo, apogee, 'ko', 'MarkerSize', 8);
    if ~isnan(t_ej), xline_local(t_ej, 'ejection'); end
    xlim([-2, max(30, t_apo + 15)]); grid on;
    xlabel('time from launch [s]'); ylabel('altitude above pad [m]');
    title(sprintf('Apogee %.0f m (%.0f ft)', apogee, apogee / 0.3048));
    legend(leg, 'Location', 'southeast');
    print(f1, [base '_altitude.png'], '-dpng', '-r150');

    f2 = figure('Name', 'Velocity', 'Visible', vis);
    k = tf >= -0.5 & tf <= 8;
    plot(tf(k), v(k), 'r-', 'LineWidth', 1.5); hold on;
    leg = {'accel integral'};
    if haveSim, plot(Sim.t, Sim.v, 'k--'); leg{end+1} = 'OpenRocket'; end
    yline_m1 = a_snd(h_acc(i_vmax));
    plot([-0.5 8], yline_m1 * [1 1], 'b:', 'LineWidth', 1); leg{end+1} = 'Mach 1 at that altitude';
    legend(leg, 'Location', 'northeast');
    grid on; xlim([-0.5 8]);
    xlabel('time from launch [s]'); ylabel('vertical velocity [m/s]');
    title(sprintf('v_{max} %.0f m/s, Mach %.2f', vmax, Mmax));
    print(f2, [base '_velocity.png'], '-dpng', '-r150');

    f3 = figure('Name', 'Acceleration', 'Visible', vis);
    k = tf >= -0.5 & tf <= max(20, t_ej + 3);
    plot(tf(k), fa(k), 'r-'); hold on;
    plot(tf(k), amag(k), '-', 'Color', [0.6 0.6 0.6]);
    grid on; xlabel('time from launch [s]'); ylabel('specific force [g]');
    legend({'axial (toward nose)', 'total magnitude'}, 'Location', 'northeast');
    title(sprintf('Peak axial %.1f g', amax_g));
    print(f3, [base '_accel.png'], '-dpng', '-r150');
    fprintf('Plots saved as %s_altitude.png, _velocity.png, _accel.png\n', base);
end
end

% ========================================================================
function warnings_out(fid, H, have_cal, pad_mag_g, tilt_deg, opt)
fprintf(fid, '\nChecks:\n');
nw = 0;
if ~have_cal
    fprintf(fid, '  - No accelerometer calibration: velocity and Mach can be off by ~10 %%. Run adxl_calibrate.m.\n'); nw = nw + 1;
elseif abs(pad_mag_g - 1) > 0.05
    fprintf(fid, '  - Pad |a| = %.3f g, not 1 g: calibration may not match this sensor.\n', pad_mag_g); nw = nw + 1;
end
if ~isnan(tilt_deg) && tilt_deg > opt.rail_deg + 5
    fprintf(fid, '  - Gravity was %.1f deg off the rocket axis on the pad (rail %.1f deg): sensor not aligned with the rocket.\n', tilt_deg, opt.rail_deg); nw = nw + 1;
end
if H.dropped > 0 || H.n_gaps > 0
    fprintf(fid, '  - Data gaps present (%d dropped, %d gaps): velocity integral may be low.\n', H.dropped, H.n_gaps); nw = nw + 1;
end
if H.saturated > 0
    fprintf(fid, '  - %d samples at the +/-200 g limit.\n', H.saturated); nw = nw + 1;
end
if H.accel_errors > 0 || H.baro_errors > 0
    fprintf(fid, '  - Sensor read errors: accel %d, baro %d.\n', H.accel_errors, H.baro_errors); nw = nw + 1;
end
if isnan(opt.T_air_C)
    fprintf(fid, '  - Air temperature not given: used the sensor die temperature. Pass T_air_C for best altitude.\n'); nw = nw + 1;
end
if nw == 0, fprintf(fid, '  none\n'); end
end

function s = pf(b)
if b, s = 'MET'; else, s = 'NOT MET'; end
end

function S = read_sim(fn)
% OpenRocket export (with field descriptions) or the plan's or_nominal.csv
fid = fopen(fn, 'r');
if fid < 0, error('analyze_flight: cannot open sim file %s', fn); end
names = {};
pos = 0;
while true
    p = ftell(fid);
    ln = fgetl(fid);
    if ~ischar(ln), break; end
    s = strtrim(ln);
    if isempty(s), continue; end
    body = s;
    if s(1) == '#', body = strtrim(s(2:end)); end
    first = strtrim(strtok(body, ','));
    if ~isempty(first) && ~isnan(str2double(first)) && s(1) ~= '#'
        pos = p; break;                       % first numeric data line
    end
    if any(strfind(lower(body), 'time')) && any(body == ',')
        names = strtrim(strsplit(body, ','));
    end
end
if isempty(names), fclose(fid); error('analyze_flight: no column names found in %s', fn); end
fseek(fid, pos, 'bof');
C = textscan(fid, repmat('%f', 1, numel(names)), 'Delimiter', ',', 'CommentStyle', '#');
fclose(fid);
low = lower(names);
it = find_col(low, {'time'});
ih = find_col(low, {'altitude', 'alt_m'});
iv = find_col(low, {'vertical velocity', 'vel_mps', 'velocity'});
if isempty(it) || isempty(ih) || isempty(iv)
    error('analyze_flight: sim file needs Time, Altitude and Vertical velocity columns');
end
n = min(cellfun(@numel, C));
S.t = C{it}(1:n); S.h = C{ih}(1:n); S.v = C{iv}(1:n);
end

function i = find_col(low, keys)
i = [];
for k = 1:numel(keys)
    for j = 1:numel(low)
        if ~isempty(strfind(low{j}, keys{k})), i = j; return; end
    end
end
end

function X = fill_nan(X)
% replace NaN rows (failed reads) with the previous good value
for c = 1:size(X, 2)
    x = X(:, c);
    bad = isnan(x);
    if all(bad), continue; end
    first = find(~bad, 1);
    x(1:first-1) = x(first);
    for k = first+1:numel(x)
        if bad(k), x(k) = x(k-1); end
    end
    X(:, c) = x;
end
end

function y = movmin_local(b, w)
% y(k) true if b(k:k+w-1) are all true
b = double(b(:));
c = conv(b, ones(w, 1));
y = false(size(b));
y(1:numel(b)-w+1) = c(w:numel(b)) == w;
end

function y = movmed_local(x, w)
x = x(:); n = numel(x); h = floor(w / 2);
y = x;
for k = 1:n
    a = max(1, k - h); b = min(n, k + h);
    y(k) = median(x(a:b));
end
end

function y = movavg_local(x, w)
x = x(:);
y = conv(x, ones(w, 1) / w, 'same');
h = floor(w / 2);
y(1:h) = x(1:h); y(end-h+1:end) = x(end-h+1:end);
end

function z = cumtrapz_local(t, y)
z = [0; cumsum(0.5 * (y(1:end-1) + y(2:end)) .* diff(t))];
end

function b = strip_ext(fn)
[p, n] = fileparts(fn);
b = fullfile(p, n);
end

function xline_local(x, label)
yl = ylim;
plot([x x], yl, 'k:');
text(x, yl(2) * 0.95, [' ' label], 'FontSize', 8);
end
