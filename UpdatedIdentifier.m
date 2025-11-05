% Slim loader: only Torque, Speed, Voltage, Current -> classify Mode
% Accepts either clean headers or logger names:
%   Time (ms) | Torque (Nm) | Actual Speed (rpm) | Current (Arms) | Output Voltage
%   X (ms)    | Control_Unit.r80[0] | Control_Unit.r63[0] | Control_Unit.r78 | Control_Unit.r72

clear; clc;

% ---------- Settings ----------
downsampleFactor = 10;   % keep every Nth row (set 1 to keep all)

% ---------- Find Excel files (current folder first, else recurse) ----------
here = pwd;
ff = dir(fullfile(here, '*.xls*'));
if isempty(ff)
    ff = dir(fullfile(here, '**', '*.xls*'));   % recursive search
end
assert(~isempty(ff), 'No Excel files found under: %s', here);
files = fullfile({ff.folder}, {ff.name});

T_all = table();

for i = 1:numel(files)
    fpath = files{i};
    TiRaw = readtable(fpath, 'VariableNamingRule','preserve');

    % Normalize obvious time header (we don't keep time in predictors)
    vn = string(TiRaw.Properties.VariableNames);
    timeIdx = find(ismember(vn, ["Time (ms)","X (ms)","time","Time"]), 1);
    if ~isempty(timeIdx), TiRaw.Properties.VariableNames{timeIdx} = 'Time (ms)'; end

    % Map columns (only the essentials)
    colMap = smartMapColumns_minimal(TiRaw);

    % Speed handling (allow filename fallback)
    if isempty(colMap.speed)
        [~, NrpmFromName] = parseTorqueSpeedFromName(fpath);
        if ~isnan(NrpmFromName)
            synthSpeed = NrpmFromName;   % use constant rpm from filename
        else
            error('No speed column found and no RPM in filename for %s', fpath);
        end
    else
        synthSpeed = NaN;   % not used
    end

    % Ensure we have the required signals
    need = {'time','torque','voltage'};    % current is optional
    for k = 1:numel(need)
        assert(~isempty(colMap.(need{k})), ...
            'Could not identify column for %s in %s', need{k}, fpath);
    end

    % Build canonical table (only the columns we want to keep)
    Ti = table();

    % Speed
    if ~isempty(colMap.speed)
        Ti.("Actual Speed (rpm)") = toDbl(TiRaw.(colMap.speed));
    else
        Ti.("Actual Speed (rpm)") = repmat(synthSpeed, height(TiRaw), 1);
    end

    % Base measurements
    Ti.("Torque (Nm)")        = toDbl(TiRaw.(colMap.torque));
    if ~isempty(colMap.current)
        Ti.("Current (Arms)") = toDbl(TiRaw.(colMap.current));
    else
        Ti.("Current (Arms)") = nan(height(TiRaw),1);   % placeholder when missing
    end
    Ti.("Output Voltage")     = toDbl(TiRaw.(colMap.voltage));

    % ----- MODE label: from filename if present, else infer from traces -----
    behStr = detectBehaviourFromName(fpath);  % used only to guide smoothing; not stored
    modeFromName = parseModeFromName(fpath);  % "const" | "linear" | "quad" | ""
    if modeFromName ~= ""
        modeLabel = modeFromName;
    else
        modeLabel = inferModeFromTrace(Ti.("Torque (Nm)"), Ti.("Actual Speed (rpm)"), behStr);
    end
    Ti.("Mode") = categorical(repmat(string(modeLabel), height(Ti), 1));

    % Optional downsample (after labels so alignment is fine)
    if downsampleFactor > 1
        Ti = Ti(1:downsampleFactor:end, :);
    end

    Ti = Ti(:, ["Torque (Nm)","Actual Speed (rpm)","Current (Arms)","Output Voltage","TS_trend_rho","Mode"]);

        % ----- Wave-behaviour feature: Torque–Speed trend (Spearman rho) -----
    ok = isfinite(Ti.("Torque (Nm)")) & isfinite(Ti.("Actual Speed (rpm)"));
    if nnz(ok) > 20
        rho = corr( Ti.("Actual Speed (rpm)")(ok), ...
                    Ti.("Torque (Nm)")(ok), ...
                    'Type','Spearman','Rows','pairwise');
    else
        rho = 0;  % fallback if too few points
    end
    % Store as a per-row scalar feature (same value for rows from this file)
    Ti.("TS_trend_rho") = repmat(rho, height(Ti), 1);


    % Accumulate
    T_all = [T_all; Ti];
end

% Basic sanity checks
sum(~isfinite(T_all.("Torque (Nm)")));
sum(~isfinite(T_all.("Actual Speed (rpm)")));
sum(~isfinite(T_all.("Current (Arms)")));
sum(~isfinite(T_all.("Output Voltage")));
T_all.Mode = categorical(T_all.Mode);
categories(T_all.Mode);   % should show ≥2 classes

assignin('base','T_all',T_all);

% Launch MATLAB's Classification Learner with Mode as the response
try
    classificationLearner(T_all, 'ResponseVarName','Mode');
catch
    classificationLearner; % open app if the table signature confuses older versions
end

% ==================== Minimal Helpers ====================

function x = toDbl(c)
    if iscell(c) || isstring(c) || iscategorical(c), c = str2double(string(c)); end
    x = double(c);
end

function beh = detectBehaviourFromName(fpath)
    % Only used as a hint for smoothing in mode inference; not stored.
    [~, base, ~] = fileparts(fpath);
    tok = regexp(lower(base), 'test(\d+)', 'tokens', 'once');
    beh = "steady";
    if ~isempty(tok)
        k = str2double(tok{1});
        if k==4, beh = "ramp_up";
        elseif k==5, beh = "ramp_down";
        else,       beh = "steady";
        end
    end
end

function [Tnm, Nrpm] = parseTorqueSpeedFromName(fpath)
    [~, base, ~] = fileparts(fpath);
    Tnm = NaN; Nrpm = NaN;
    t = regexp(base, '([\d\.]+)\s*[_-]?\s*nm', 'tokens', 'ignorecase');
    if ~isempty(t), Tnm = str2double(t{1}{1}); end
    n = regexp(base, '([\d\.]+)\s*[_-]?\s*rpm', 'tokens', 'ignorecase');
    if ~isempty(n), Nrpm = round(str2double(n{1}{1})); end
end

function mode = parseModeFromName(fpath)
    [~, base, ~] = fileparts(fpath);
    s = lower(base);
    if contains(s, "quad")
        mode = "quad";
    elseif contains(s, "linear")
        mode = "linear";
    elseif contains(s, "const") || contains(s, "constant")
        mode = "const";
    else
        mode = "";
    end
end

function m = inferModeFromTrace(T, rpm, behStr)
% Use only torque & speed to decide among {const, linear, quad}.
    T   = double(T(:));
    rpm = double(rpm(:));
    ok  = isfinite(T) & isfinite(rpm) & (rpm > 0);
    T   = T(ok); rpm = rpm(ok);

    if nargin < 3 || isempty(behStr), behStr = "steady"; end
    if isempty(T) || numel(T) < 20
        m = "const"; return;
    end

    if ~startsWith(string(behStr), "steady") && numel(T) > 200
        k = 11;
        T   = movmedian(T,   k, 'omitnan');
        rpm = movmedian(rpm, k, 'omitnan');
        ok  = isfinite(T) & isfinite(rpm) & (rpm > 0);
        T = T(ok); rpm = rpm(ok);
    end

    omega = rpm * 0.10472;  % rad/s
    nobs = numel(T);

    % Candidate 1: constant torque
    T0   = median(T,'omitnan');
    SSE1 = sum((T - T0).^2,'omitnan');
    AIC1 = nobs*log(max(SSE1,eps)/nobs) + 2*1;

    % Candidate 2: linear in omega with fixed intercept Tc in {0.2, 0.3} Nm
    Tc_set = [0.2, 0.3];
    SSE2 = inf;
    for Tc = Tc_set
        kv  = sum(omega.*(T - Tc),'omitnan') / max(sum(omega.^2,'omitnan'), eps);
        SSE2 = min(SSE2, sum((Tc + kv*omega - T).^2,'omitnan'));
    end
    AIC2 = nobs*log(max(SSE2,eps)/nobs) + 2*1;

    % Candidate 3: quadratic through origin (kq * omega^2)
    xq   = omega.^2;
    kq   = sum(xq.*T,'omitnan') / max(sum(xq.^2,'omitnan'), eps);
    SSE3 = sum((kq*xq - T).^2,'omitnan');
    AIC3 = nobs*log(max(SSE3,eps)/nobs) + 2*1;

    [~, which] = min([AIC1, AIC2, AIC3]);
    if which==1, m = "const";
    elseif which==2, m = "linear";
    else, m = "quad";
    end
end

function colMap = smartMapColumns_minimal(T)
% Minimal robust mapper for time, speed, torque, current, voltage only.
    vn  = string(T.Properties.VariableNames);
    vnn = lower(regexprep(vn,'[\s_\-\(\)\[\]\.]+' ,''));

    colMap = struct('time','','speed','','torque','','current','','voltage','');

    % Time
    if ismember("Time (ms)", vn), colMap.time = "Time (ms)"; end
    if isempty(colMap.time)
        tidx = find(ismember(vn, ["X (ms)","time","Time"]), 1);
        if ~isempty(tidx), colMap.time = vn(tidx); end
    end

    % Hard-map known logger tags
    speedCandidates   = ["Control_Unit.r63[0]","C2:Control_Unit_r63 0"];
    torqueCandidates  = ["Control_Unit.r80[0]","Control_Unit.r80","C0:Control_Unit_r80 0","C0:Control_Unit_r80","Torque (Nm)","Torque","Torque actual value"];
    currentCandidates = ["Control_Unit.r78","C1:Control_Unit_r78","C1:Control_Unit_r78 0","Current (Arms)","Line current (A)","Current","CurrentA","Iline"];
    voltageCandidates = ["Control_Unit.r72","Control_Unit.r72[0]","C3:Control_Unit_r72","C3:Control_Unit_r72 0","Output Voltage","Voltage"];

    pickFirst = @(cands) vn(find(ismember(vn, cands),1,'first'));

    hit = pickFirst(speedCandidates);   if ~isempty(hit), colMap.speed   = hit; end
    hit = pickFirst(torqueCandidates);  if ~isempty(hit), colMap.torque  = hit; end
    hit = pickFirst(currentCandidates); if ~isempty(hit), colMap.current = hit; end
    hit = pickFirst(voltageCandidates); if ~isempty(hit), colMap.voltage = hit; end

    % Direct / clean-header matches
    if isempty(colMap.speed)
        idx = find(ismember(vnn, ["actualspeed(rpm)","speed(rpm)","actualspeed","speed"]),1);
        if ~isempty(idx), colMap.speed = vn(idx); end
    end
    if isempty(colMap.torque)
        idx = find(ismember(vnn, ["torque(nm)","torque"]),1);
        if ~isempty(idx), colMap.torque = vn(idx); end
    end
    if isempty(colMap.current)
        idx = find(ismember(vnn, ["current(arms)","linecurrent(a)","currenta","arms","iline","current"]),1);
        if ~isempty(idx), colMap.current = vn(idx); end
    end
    if isempty(colMap.voltage)
        idx = find(ismember(vnn, ["outputvoltage","linetolinevoltage(v)","voltagev","vout","volt","voltage"]),1);
        if ~isempty(idx), colMap.voltage = vn(idx); end
    end
end
