function [v_cmd, w_cmd, fsm_state, crc_ok] = champion_simulink_step(t, uart_pkt, xr, yr, th)
%CHAMPION_SIMULINK_STEP Decode UART and step the shared ChampionController.
%   Automatically resets persistent controller state at t == 0 (or on a new sim
%   run where t < last_t) so repeated sim() runs in one session are bit-identical.

    persistent ctrl last_t
    if isempty(ctrl) || isempty(last_t) || (t <= 0.0) || (t < last_t)
        ctrl = ChampionController(0.02);
    end
    last_t = t;

    crc_ok = 0.0;
    det = false;
    zr = 0.0;
    zb = 0.0;
    fov_rad = deg2rad(60.0);

    pkt = uint8(uart_pkt(:));
    if numel(pkt) >= 12
        crc = uint8(0);
        for i = 3:10
            crc = bitxor(crc, pkt(i));
            for b = 1:8
                if bitand(crc, uint8(128)) ~= 0
                    crc = bitxor(bitshift(crc, 1), uint8(7));
                else
                    crc = bitshift(crc, 1);
                end
            end
        end
        crc_ok = double((pkt(1) == 170) && (pkt(2) == 85) && (pkt(12) == 13) && (crc == pkt(11)));
        if crc_ok > 0.5 && bitand(pkt(3), uint8(1)) ~= 0
            det = true;
            b_i16 = typecast(pkt(5:6), 'int16');
            r_u16 = typecast(pkt(7:8), 'uint16');
            zb = (double(b_i16) / 10000.0) * (fov_rad / 2);
            zr = double(r_u16) / 1000.0;
        end
    end

    obstacles = [5.2, 0.85, 0.42];
    [v_cmd, w_cmd, st] = ctrl.step(det, zr, zb, xr, yr, th, obstacles);
    fsm_state = double(st);
end
