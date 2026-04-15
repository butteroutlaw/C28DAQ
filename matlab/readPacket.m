function pkt = readPacket(sp)
% readPacket — read and decode one 9-byte C28DAQ frame from a serial port.
%
% Returns a struct with fields:
%   channel_id : uint8 channel number from the packet (or [] if unknown)
%   data_type  : uint8 0=uint16  1=int16  2=float32  3=uint32
%   value      : double decoded payload value
%   valid      : true if checksum passed
%   corrupt    : true if checksum failed (caller can request retransmit)
%
% Returns [] on framing error (header/terminator mismatch — buffer is out of
% sync). The caller should keep polling so byte alignment can recover.

HEADER     = 0xAA;
TERMINATOR = 0x55;
PACKET_LEN = 9;

pkt = [];

if sp.NumBytesAvailable < PACKET_LEN
    return;
end

raw = read(sp, PACKET_LEN, 'uint8');

% Framing check — header at byte 1, terminator at byte 9. If either is wrong,
% the read was misaligned; bail and let the caller try again.
if raw(1) ~= HEADER || raw(9) ~= TERMINATOR
    return;
end

channel_id = raw(2);
data_type  = raw(3);
payload    = raw(4:7);
checksum   = raw(8);

expected = bitxor(channel_id, data_type);
expected = bitxor(expected, payload(1));
expected = bitxor(expected, payload(2));
expected = bitxor(expected, payload(3));
expected = bitxor(expected, payload(4));

% Checksum failure — return a struct flagged corrupt so receiveArray can
% trigger CMD_RETRY_ARRAY immediately instead of waiting for a timeout.
if checksum ~= expected
    pkt.channel_id = channel_id;
    pkt.data_type  = data_type;
    pkt.value      = NaN;
    pkt.valid      = false;
    pkt.corrupt    = true;
    return;
end

switch data_type
    case 0  % uint16 — value in low 2 bytes, high 2 bytes zero-padded
        value = double(typecast(uint8(payload(1:2)), 'uint16'));
    case 1  % int16
        value = double(typecast(uint8(payload(1:2)), 'int16'));
    case 2  % float32
        value = double(typecast(uint8(payload(1:4)), 'single'));
    case 3  % uint32 — full 4 bytes
        value = double(typecast(uint8(payload(1:4)), 'uint32'));
    otherwise
        return;  % unknown type — treat as framing error
end

pkt.channel_id = channel_id;
pkt.data_type  = data_type;
pkt.value      = value;
pkt.valid      = true;
pkt.corrupt    = false;

end
