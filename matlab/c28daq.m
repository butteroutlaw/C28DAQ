function results = c28daq(nTrials)
% c28daq — run one or more DSP acquisition trials and return the arrays.
%
%   results = c28daq()         % run 1 trial
%   results = c28daq(5)        % run 5 trials
%
% Returns a (nTrials × nArrays) cell array. results{t, k} is the k-th 2D
% array (numeric matrix) returned by the DSP on trial t. nArrays is set by
% how many c28daq_send_2d_*() calls the firmware makes inside processData()
% — anywhere from 1 to 32. Trailing empty array slots are trimmed.
%
% Side effects:
%   - Flashes Debug/C28DAQ.out via TI Debug Server Scripting (DSS).
%   - Opens the serial port from config().COM_PORT for the duration of the run.
%   - Plots one figure per trial.
%   - Saves a timestamped .mat file to the current folder.
%
% The firmware stays running on the MCU after this returns, ready for the
% next c28daq() call. Use c28daq_halt() to stop it cleanly.
%
% Wire protocol per trial (see uart_driver.c for the DSP side):
%   MATLAB → DSP : CMD_REQUEST
%   DSP → MATLAB : STATUS_ACK
%   DSP → MATLAB : STATUS_DONE
%   for each array the DSP wants to send:
%       DSP → MATLAB : STATUS_DIM (high16 = array index)
%       DSP → MATLAB : rows, cols, then rows*cols data packets
%       on corruption: MATLAB → DSP CMD_RETRY_ARRAY + index, DSP retransmits
%   DSP → MATLAB : STATUS_STOP

if nargin < 1, nTrials = 1; end

cfg = config();

% ── Protocol constants — must match channel_ids.h ───────────────────────────
CH_STATUS         = 30;
CH_ARRAY_BASE     = 40;
NUM_ARRAY_SLOTS   = 32;            % CH_ARRAY_MAX_COUNT
CMD_REQUEST       = uint8(1);
CMD_RETRY_ARRAY   = uint8(3);
STATUS_ACK        = 1;
STATUS_DONE       = 2;
STATUS_DIM        = 3;
STATUS_STOP       = 4;
STATUS_RETRY_ACK  = 6;

ACK_TIMEOUT_S     = 5;
DONE_TIMEOUT_S    = 30;
DATA_TIMEOUT_S    = 60;
MAX_RETRIES       = 3;

% ── Flash firmware via DSS ──────────────────────────────────────────────────
flashFirmware(cfg);

% ── Open serial port ────────────────────────────────────────────────────────
fprintf('Opening %s @ %d baud...\n', cfg.COM_PORT, cfg.BAUD_RATE);
sp = serialport(cfg.COM_PORT, cfg.BAUD_RATE);
sp.DataBits = 8;
sp.Parity   = 'none';
sp.StopBits = 1;
sp.Timeout  = 5;
flush(sp);
cleanup = onCleanup(@() safeDelete(sp));  %#ok<NASGU>

% ── Trial loop ──────────────────────────────────────────────────────────────
results     = cell(nTrials, NUM_ARRAY_SLOTS);
maxArrayIdx = 0;

for trial = 1:nTrials
    fprintf('── Trial %d / %d ─────────────────────────────\n', trial, nTrials);

    % REQUEST
    fprintf('Sending REQUEST...\n');
    write(sp, CMD_REQUEST, 'uint8');

    % ACK
    if ~waitForStatus(sp, CH_STATUS, STATUS_ACK, CMD_REQUEST, ACK_TIMEOUT_S)
        error('Trial %d: no ACK within %gs.', trial, ACK_TIMEOUT_S);
    end
    fprintf('ACK received.\n');

    % DONE
    if ~waitForStatus(sp, CH_STATUS, STATUS_DONE, [], DONE_TIMEOUT_S)
        error('Trial %d: timeout waiting for DONE.', trial);
    end
    fprintf('DONE received. Streaming arrays...\n');

    % Arrays — read STATUS_DIM packets and dispatch to receiveArray until STOP
    trialArrays  = cell(1, NUM_ARRAY_SLOTS);
    stopReceived = false;
    tStart       = tic;
    while ~stopReceived && toc(tStart) < DATA_TIMEOUT_S
        pkt = readPacket(sp);
        if isempty(pkt) || pkt.channel_id ~= CH_STATUS || ~pkt.valid
            pause(0.0005);
            continue;
        end
        flag = bitand(uint32(pkt.value), uint32(0xFFFF));
        ctx  = bitshift(uint32(pkt.value), -16);

        if flag == STATUS_DIM
            arrIdx = double(ctx);
            if arrIdx < 0 || arrIdx >= NUM_ARRAY_SLOTS
                warning('Trial %d: array index %d out of range, skipping.', trial, arrIdx);
                continue;
            end
            ch = CH_ARRAY_BASE + arrIdx;
            [buf, ok] = receiveArray(sp, ch, arrIdx, ...
                                     CMD_RETRY_ARRAY, STATUS_RETRY_ACK, ...
                                     CH_STATUS, DATA_TIMEOUT_S, MAX_RETRIES);
            if ~ok
                error('Trial %d: array %d failed after %d retries.', ...
                      trial, arrIdx, MAX_RETRIES);
            end
            trialArrays{arrIdx + 1} = buf;
            maxArrayIdx = max(maxArrayIdx, arrIdx + 1);
            fprintf('  Array %d received (%d×%d).\n', arrIdx, size(buf,1), size(buf,2));

        elseif flag == STATUS_STOP
            stopReceived = true;
        end
    end

    if ~stopReceived
        warning('Trial %d: no STOP packet — data may be incomplete.', trial);
    end

    results(trial, :) = trialArrays;
    fprintf('Trial %d complete.\n\n', trial);
end

% ── Trim trailing empty slots ───────────────────────────────────────────────
if maxArrayIdx > 0
    results = results(:, 1:maxArrayIdx);
else
    results = {};
end

fprintf('All trials complete. Firmware still running on MCU.\n');

% ── Plot & save ─────────────────────────────────────────────────────────────
plotResults(results);
saveResults(results, nTrials);

end % c28daq

% ─────────────────────────────────────────────────────────────────────────────
% Local helpers
% ─────────────────────────────────────────────────────────────────────────────

function safeDelete(sp)
if ~isempty(sp) && isvalid(sp)
    delete(sp);
end
end

% Generates loadAndRun.js, runs DSS to flash and start the firmware async.
% After this returns, the MCU is running its command loop on UART.
function flashFirmware(cfg)
outFile    = fullfile(cfg.PROJECT_PATH, 'Debug', 'C28DAQ.out');
ccxmlFile  = fullfile(cfg.PROJECT_PATH, 'targetConfigs', 'TMS320F28379D.ccxml');
jsScript   = fullfile(cfg.PROJECT_PATH, 'loadAndRun.js');
dssExe     = fullfile(cfg.DSS_PATH,     'dss.bat');

if ~isfile(outFile)
    error('Firmware not found: %s\nBuild the CCS project first.', outFile);
end
if ~isfile(ccxmlFile)
    error('Target config not found: %s\nCheck PROJECT_PATH in config.m.', ccxmlFile);
end
if ~isfile(dssExe)
    error('DSS not found: %s\nCheck DSS_PATH in config.m.', dssExe);
end

% Escape backslashes for JavaScript string literals
outFileJS   = strrep(outFile,   '\', '\\');
ccxmlFileJS = strrep(ccxmlFile, '\', '\\');

fid = fopen(jsScript, 'w');
if fid == -1
    error('Could not write %s', jsScript);
end
fprintf(fid, '// Auto-generated by c28daq.m — do not edit by hand\n');
fprintf(fid, 'importPackage(Packages.com.ti.debug.engine.scripting);\n');
fprintf(fid, 'importPackage(Packages.com.ti.ccstudio.scripting.environment);\n');
fprintf(fid, 'importPackage(Packages.java.lang);\n');
fprintf(fid, 'var script = ScriptingEnvironment.instance();\n');
fprintf(fid, 'var server = script.getServer("DebugServer.1");\n');
fprintf(fid, 'server.setConfig("%s");\n', ccxmlFileJS);
fprintf(fid, 'var ds = server.openSession("Texas Instruments XDS100v2 USB Debug Probe/C28xx_CPU1");\n');
fprintf(fid, 'ds.target.connect();\n');
fprintf(fid, 'ds.memory.loadProgram("%s");\n', outFileJS);
% runAsynch (not run) — firmware loop is infinite, run() would hang DSS forever.
% No ds.target.disconnect() — that resets the XDS100v2 and kills the firmware.
fprintf(fid, 'ds.target.runAsynch();\n');
fprintf(fid, 'server.stop();\n');
fclose(fid);

fprintf('Loading firmware via DSS...\n');
[status, result] = system(sprintf('"%s" "%s"', dssExe, jsScript));
if status ~= 0 || contains(result, 'exception') || contains(result, 'Error')
    error('DSS failed.\nOutput: %s', result);
end
fprintf('Firmware running. Waiting 3s for boot...\n\n');
pause(3);
end

% Polls the serial port for a status packet matching `flagWanted`. If
% `expectedHigh16` is non-empty, also requires the high16 byte to match.
% Returns true on match, false on timeout.
function ok = waitForStatus(sp, ch, flagWanted, expectedHigh16, timeoutS)
ok     = false;
tStart = tic;
while toc(tStart) < timeoutS
    pkt = readPacket(sp);
    if ~isempty(pkt) && pkt.valid && pkt.channel_id == ch
        flag = bitand(uint32(pkt.value), uint32(0xFFFF));
        if flag == flagWanted
            if isempty(expectedHigh16)
                ok = true; return;
            end
            high16 = bitshift(uint32(pkt.value), -16);
            if high16 == expectedHigh16
                ok = true; return;
            end
        end
    end
    pause(0.001);
end
end

% Receives one array: rows packet, cols packet, then rows*cols data packets.
% On any corrupt packet, requests CMD_RETRY_ARRAY and retransmits up to
% maxRetries times. Returns [buf, true] on success, [[], false] on failure.
function [buf, ok] = receiveArray(sp, ch, arrIdx, CMD_RETRY, STATUS_RETRY_ACK, ...
                                  CH_STATUS, timeoutS, maxRetries)
buf = [];
ok  = false;

for attempt = 1:maxRetries + 1
    rowsPkt = waitForArrayPacket(sp, ch, timeoutS);
    if isempty(rowsPkt) || rowsPkt.corrupt
        if ~sendRetry(sp, arrIdx, CMD_RETRY, STATUS_RETRY_ACK, CH_STATUS, timeoutS), return; end
        continue;
    end
    rows = rowsPkt.value;

    colsPkt = waitForArrayPacket(sp, ch, timeoutS);
    if isempty(colsPkt) || colsPkt.corrupt
        if ~sendRetry(sp, arrIdx, CMD_RETRY, STATUS_RETRY_ACK, CH_STATUS, timeoutS), return; end
        continue;
    end
    cols = colsPkt.value;

    tmp = zeros(rows, cols);
    corrupted = false;
    for r = 1:rows
        for c = 1:cols
            dp = waitForArrayPacket(sp, ch, timeoutS);
            if isempty(dp) || dp.corrupt
                corrupted = true;
                break;
            end
            tmp(r, c) = dp.value;
        end
        if corrupted, break; end
    end

    if corrupted
        if attempt <= maxRetries
            if ~sendRetry(sp, arrIdx, CMD_RETRY, STATUS_RETRY_ACK, CH_STATUS, timeoutS), return; end
            continue;
        else
            return;
        end
    end

    buf = tmp; ok = true; return;
end
end

% Wait for next packet on the given array channel — return it whether valid
% or corrupt (so receiveArray can detect corruption rather than timing out).
function pkt = waitForArrayPacket(sp, ch, timeoutS)
pkt    = [];
tStart = tic;
while toc(tStart) < timeoutS
    if sp.NumBytesAvailable >= 9
        p = readPacket(sp);
        if ~isempty(p) && p.channel_id == ch
            if ~isfield(p, 'corrupt'), p.corrupt = false; end
            pkt = p; return;
        end
    end
    pause(0.0005);
end
end

% Send CMD_RETRY_ARRAY + arrIdx, wait for STATUS_RETRY_ACK, then consume
% the DSP's STATUS_DIM that begins the retransmit. Returns true on success.
function ok = sendRetry(sp, arrIdx, CMD_RETRY, STATUS_RETRY_ACK, CH_STATUS, timeoutS)
ok = false;
fprintf('  Requesting retransmit of array %d...\n', arrIdx);
flush(sp);
write(sp, CMD_RETRY,     'uint8');
write(sp, uint8(arrIdx), 'uint8');

tStart = tic;
while toc(tStart) < timeoutS
    if sp.NumBytesAvailable >= 9
        p = readPacket(sp);
        if ~isempty(p) && p.valid && p.channel_id == CH_STATUS
            flag    = bitand(uint32(p.value), uint32(0xFFFF));
            high16  = bitshift(uint32(p.value), -16);
            if flag == STATUS_RETRY_ACK && high16 == arrIdx
                ok = true;
                % Consume the STATUS_DIM that immediately follows the ACK,
                % so the caller's next read starts at the rows packet.
                tDim = tic;
                while toc(tDim) < timeoutS
                    if sp.NumBytesAvailable >= 9
                        dimPkt = readPacket(sp);
                        if ~isempty(dimPkt) && dimPkt.valid && dimPkt.channel_id == CH_STATUS
                            dimFlag = bitand(uint32(dimPkt.value), uint32(0xFFFF));
                            if dimFlag == 3, return; end  % STATUS_DIM consumed
                        end
                    end
                    pause(0.0005);
                end
                return;
            end
        end
    end
    pause(0.001);
end
fprintf('  WARNING: no RETRY_ACK for array %d.\n', arrIdx);
end

function plotResults(results)
[nTrials, nArrays] = size(results);
if nTrials == 0 || nArrays == 0, return; end
for t = 1:nTrials
    figure('Name', sprintf('C28DAQ Trial %d / %d', t, nTrials), 'NumberTitle', 'off');
    for k = 1:nArrays
        subplot(nArrays, 1, k);
        data = results{t, k};
        if isempty(data)
            title(sprintf('Array %d — no data', k - 1));
            continue;
        end
        if size(data, 1) == 1
            plot(data); xlabel('Column index');
        else
            imagesc(data); colorbar;
            xlabel('Column'); ylabel('Row');
        end
        title(sprintf('Array %d  [%d×%d]', k - 1, size(data,1), size(data,2)));
        grid on;
    end
end
end

function saveResults(results, nTrials)
timestamp = datestr(now, 'yyyymmdd_HHMMSS');  %#ok<DATST>
filename  = sprintf('c28daq_%dtrials_%s.mat', nTrials, timestamp);
save(filename, 'results', 'nTrials');
fprintf('Saved to %s\n', filename);
end
