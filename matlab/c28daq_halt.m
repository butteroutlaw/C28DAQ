function c28daq_halt()
% c28daq_halt — stop the running firmware cleanly without cutting power.
%
%   c28daq_halt()
%
% Sends CMD_HALT (0x02) over UART. The firmware exits its command loop and
% drops into a tight while(1). The MCU stays powered, ADC stays initialized,
% and any external power converter the DSP was driving is unaffected.
%
% Use before re-flashing with c28daq() if the firmware is already running.

cfg = config();

CMD_HALT       = uint8(2);
CH_STATUS      = 30;
STATUS_ACK     = 1;
STATUS_HALTED  = 5;
TIMEOUT_S      = 3;

fprintf('Opening %s...\n', cfg.COM_PORT);
sp = serialport(cfg.COM_PORT, cfg.BAUD_RATE);
sp.DataBits = 8;
sp.Parity   = 'none';
sp.StopBits = 1;
sp.Timeout  = 2;
flush(sp);
cleanup = onCleanup(@() delete(sp));  %#ok<NASGU>

fprintf('Sending HALT...\n');
write(sp, CMD_HALT, 'uint8');

ackSeen = false;
tStart  = tic;
while toc(tStart) < TIMEOUT_S
    if sp.NumBytesAvailable >= 9
        pkt = readPacket(sp);
        if ~isempty(pkt) && pkt.valid && pkt.channel_id == CH_STATUS
            flag = bitand(uint32(pkt.value), uint32(0xFFFF));
            if flag == STATUS_ACK
                ackSeen = true;
                fprintf('ACK received.\n');
            elseif flag == STATUS_HALTED
                fprintf('Firmware halted. MCU still powered.\n');
                return;
            end
        end
    end
    pause(0.001);
end

if ackSeen
    warning('c28daq_halt: ACK received but no HALTED packet within %gs.', TIMEOUT_S);
else
    warning('c28daq_halt: no response from firmware. Is it running?');
end
end
