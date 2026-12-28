function [msg, valid] = decode_uart_frame(frame)
%DECODE_UART_FRAME Unpacks & validates a 12-byte UART frame with CRC-8.
%   Mirrors the ATSAME70-XULT MCU receiver side.

    msg = struct('detected', 0, 'isFace', 0, 'targetId', 0, ...
        'bearingNorm', 0.0, 'estRangeM', 0.0, 'confidence', 0.0, 'frameId', 0);
    valid = false;

    if numel(frame) ~= 12
        return;
    end
    frame = uint8(frame(:)');
    if frame(1) ~= uint8(170) || frame(2) ~= uint8(85) || frame(12) ~= uint8(13)
        return;
    end

    payload = frame(3:10);
    crcCalc = crc8_compute(payload);
    if crcCalc ~= frame(11)
        return;
    end

    valid = true;
    flags = payload(1);
    msg.detected = double(bitand(flags, uint8(1)) ~= 0);
    msg.isFace   = double(bitand(flags, uint8(2)) ~= 0);
    msg.targetId = double(payload(2));

    bearingI16 = typecast(payload(3:4), 'int16');
    msg.bearingNorm = double(bearingI16) / 10000.0;

    rangeU16 = typecast(payload(5:6), 'uint16');
    msg.estRangeM = double(rangeU16) / 1000.0;

    msg.confidence = double(payload(7)) / 255.0;
    msg.frameId    = double(payload(8));
end

function crc = crc8_compute(bytes)
    crc = uint8(0);
    poly = uint8(7);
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
