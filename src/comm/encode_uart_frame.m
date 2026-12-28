function frame = encode_uart_frame(detected, isFace, bearingNorm, estRangeM, confidence, frameId)
%ENCODE_UART_FRAME Packs perception output into a 12-byte UART binary frame.
%   Mirrors the PolarFire SoC Video Kit -> ATSAME70-XULT inter-board protocol:
%     Byte 1-2 : Header     [0xAA, 0x55]
%     Byte 3   : Flags      bit0=detected, bit1=isFace
%     Byte 4   : Reserved   (target ID = 1 when detected)
%     Byte 5-6 : Bearing    int16  scaled by 10000 (range [-1.0, +1.0])
%     Byte 7-8 : Range      uint16 in millimeters [0, 65535]
%     Byte 9   : Confidence uint8  scaled [0, 255]
%     Byte 10  : Frame ID   uint8  rolling counter
%     Byte 11  : CRC-8      polynomial 0x07 over bytes 3..10
%     Byte 12  : Footer     0x0D

    flags = uint8(0);
    if detected > 0.5
        flags = bitor(flags, uint8(1));
    end
    if isFace > 0.5
        flags = bitor(flags, uint8(2));
    end
    targetId = uint8(detected > 0.5);

    bearingClamped = max(-1.0, min(1.0, double(bearingNorm)));
    bearingI16 = int16(round(bearingClamped * 10000));
    bearingBytes = typecast(bearingI16, 'uint8'); % little-endian

    rangeMm = max(0, min(65535, round(double(estRangeM) * 1000)));
    rangeU16 = uint16(rangeMm);
    rangeBytes = typecast(rangeU16, 'uint8');

    confU8 = uint8(max(0, min(255, round(double(confidence) * 255))));
    idU8   = uint8(mod(double(frameId), 256));

    payload = [flags, targetId, bearingBytes(1), bearingBytes(2), ...
               rangeBytes(1), rangeBytes(2), confU8, idU8];
    crc = crc8_compute(payload);

    frame = [uint8(170), uint8(85), payload, crc, uint8(13)]; % 0xAA, 0x55, ..., 0x0D
end

function crc = crc8_compute(bytes)
    crc = uint8(0);
    poly = uint8(7); % 0x07
    for i = 1:numel(bytes)
        crc = bitxor(crc, bytes(i));
        for b = 1:8
            if bitand(crc, uint8(128)) ~= 0
                crc = bitxor(bitshift(crc, 1), poly);
            else
                crc = bitshift(crc, 1);
            end
        end
    end
end
