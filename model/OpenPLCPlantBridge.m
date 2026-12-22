classdef OpenPLCPlantBridge < matlab.System
    % OpenPLCPlantBridge  Closed-loop SiL Modbus TCP bridge for solar_tracker_sil.slx
    % Implements docs/variable_map.md (%MW0..%MW9 and %MW40 Plant->PLC, %MW20..%MW38 PLC->Plant).
    % Uses MATLAB Industrial Communication Toolbox modbus('tcpip', ...).
    %
    % Synchronised time: each message tells the PLC how much simulated time has passed since the last one, and the
    % PLC advances its clock once per message (%MW40 = 1). The bridge waits until the PLC has processed it (%MW38).
    % So a slow link only makes the run longer; it does not change the result.
    %   motor on:  one message every CommStepSec
    %   motor off: one message every AccelX * CommStepSec at most, less if the target would move
    %              more than 0.04 deg or a start is near. From 0.93 deg of error it reads every
    %              sample until the motor starts: sensor noise decides when the motor starts (at 1.05 deg), so skipping samples would
    %              change that moment

    properties (Nontunable)
        Host        = '127.0.0.1'
        Port        = 502
        Timeout     = 2.0
        DaySel      = 0    % 0=Mar20, 1=Jun21, 2=Sep22, 3=Dec21
        AccelX      = 1    % 1..120 longest step with the motor off, in units of CommStepSec
        SlopeMode   = 1    % 0=Flat(0 deg), 1=Sloped(+10 deg)
        StartMin    = 420  % Initial simulated clock time-of-day [min] (default 07:00)
        CommStepSec = 0.05 % Block step [s]. Keep it at one PLC scan
        AutoResetCommOnStart = true % Clear pre-compile Plant Comm Loss latch once in setupImpl
    end

    properties (Access = private)
        MbClient
        HbCount
        SimMin
        Pending     % block steps since the last message
        NextAt      % send again when Pending reaches this
        Rate        % speed of the target in each minute of the day [deg/s]
        Last        % last PLC outputs
        Near        % true from 0.93 deg of error until the motor starts
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.MbClient = modbus('tcpip', obj.Host, obj.Port, 'Timeout', obj.Timeout);
            obj.HbCount  = 1;
            obj.SimMin   = double(obj.StartMin);
            obj.Pending  = 1;
            obj.NextAt   = 1;
            obj.Last     = zeros(1, 7);
            obj.Near     = false;
            names = {'mar_equinox', 'jun_solstice', 'sep_equinox', 'dec_solstice'};
            kinds = {'flat', 'sloped'};
            root  = fileparts(fileparts(mfilename('fullpath')));
            tbl   = readtable(fullfile(root, 'tracking', 'plc_angle_table.csv'));
            ang   = tbl.([names{obj.DaySel + 1} '_' kinds{obj.SlopeMode + 1} '_deg']);
            r     = abs(diff([ang; ang(end)])) / 60;
            obj.Rate = max(r, [r(2:end); 0]);
            write(obj.MbClient, 'holdingregs', 41, 1, 'int16');   % from here the PLC clock waits for the model
            % If Simulink compile time (> 3 s) tripped pre-start Plant Comm Loss (bit 5 = 32),
            % optionally clear it cleanly once and wait through the 2 s START self-check.
            if obj.AutoResetCommOnStart
                dmin = mod(round(obj.SimMin * 10.0), 14400);
                % Until the model runs, report the row on its target, so the motor is off in every start
                write(obj.MbClient, 'holdingregs', 5, [dmin, double(obj.DaySel)], 'int16');
                write(obj.MbClient, 'holdingregs', 9, [double(obj.SlopeMode), 0], 'int16');
                pause(0.15);
                on_target = double(read(obj.MbClient, 'holdingregs', 37, 1, 'int16'));
                for k = 1:4
                    obj.HbCount = mod(obj.HbCount, 29999) + 1;
                    write(obj.MbClient, 'holdingregs', 1, ...
                        [on_target, 20, 0, 0, dmin, double(obj.DaySel), 1, double(obj.HbCount), double(obj.SlopeMode), 0], 'int16');
                    pause(0.08);
                end
                rx = read(obj.MbClient, 'holdingregs', 21, 8, 'int16');
                if double(rx(1)) == 5 && double(rx(7)) == 0
                    seq = mod(double(read(obj.MbClient, 'holdingregs', 12, 1, 'int16')) + 1, 29000) + 1;
                    write(obj.MbClient, 'holdingregs', 11, [7, seq], 'int16'); % FAULT_RESET
                end
                % Wait through 2.0 s START self-check while ticking plant heartbeat
                t_w = tic;
                while toc(t_w) < 2.6
                    obj.HbCount = mod(obj.HbCount, 29999) + 1;
                    write(obj.MbClient, 'holdingregs', 8, double(obj.HbCount), 'int16');
                    st = double(read(obj.MbClient, 'holdingregs', 21, 1, 'int16'));
                    if st == 1 || st == 2 || st == 3
                        break;
                    end
                    pause(0.10);
                end
            end
        end

        function [u_cmd, plc_state, plc_target_deg, plc_alarms, plc_starts] = stepImpl( ...
                obj, incl_deg, wind_ms, curr_a, lim_east, lim_west, hb_enable)
            if obj.Pending >= obj.NextAt
                exchange(obj, incl_deg, wind_ms, curr_a, lim_east, lim_west, hb_enable);
            end
            obj.Pending = obj.Pending + 1;
            obj.SimMin  = mod(obj.SimMin + obj.CommStepSec / 60.0, 1440.0);

            plc_state      = obj.Last(1);           % %MW20
            u_cmd          = obj.Last(2) / 1000.0;  % %MW21 (-1.0..+1.0)
            plc_target_deg = obj.Last(3) / 100.0;   % %MW22
            plc_starts     = obj.Last(6);           % %MW25
            plc_alarms     = obj.Last(7);           % %MW26
        end

        function exchange(obj, incl_deg, wind_ms, curr_a, lim_east, lim_west, hb_enable)
            alive = hb_enable > 0.5;   % false: plant communication loss test
            if alive
                obj.HbCount = mod(obj.HbCount, 29999) + 1;
            end
            % Pack Plant -> PLC registers (%MW0..%MW9 -> 1-based addresses 1..10)
            lim_bits = double(lim_east > 0.5) + 2.0 * double(lim_west > 0.5);
            ds   = floor(obj.SimMin * 600.0 + 1e-6);   % clock in 0.1 s
            tx = [ ...
                round(incl_deg * 100.0), ...
                round(wind_ms * 10.0), ...
                round(curr_a * 100.0), ...
                lim_bits, ...
                mod(floor(ds / 60), 14400), ...
                double(obj.DaySel), ...
                obj.Pending, ...              % simulated time since the last message, in PLC scans
                double(obj.HbCount), ...
                double(obj.SlopeMode), ...
                mod(ds, 60) ...
            ];
            write(obj.MbClient, 'holdingregs', 1, tx, 'int16');

            % Read PLC -> Plant registers (%MW20..%MW38 -> 1-based 21..39) once the PLC has used this message
            t0 = tic;
            while true
                rx = double(read(obj.MbClient, 'holdingregs', 21, 19, 'int16'));
                if rx(19) == obj.HbCount, break; end
                assert(toc(t0) < 2.0, 'The PLC does not process the messages of the model');
            end
            if ~alive, pause(obj.CommStepSec); end   % nothing to wait for: keep close to real time
            obj.Last    = rx(1:7);
            obj.Pending = 0;
            obj.NextAt  = 1;
            reversing = mod(floor(rx(15) / 4), 2) == 1;   % %MW34 bit 2
            if rx(2) ~= 0, obj.Near = false; end
            if rx(2) == 0 && alive && ~reversing
                obj.NextAt = max(1, double(obj.AccelX));
                if rx(1) == 2
                    r = obj.Rate(floor(obj.SimMin) + 1);
                    if r > 0, obj.NextAt = max(1, min(obj.NextAt, floor(0.04 / (r * obj.CommStepSec)))); end
                    err = abs(rx(5)) / 100;                       % %MW24, starts at 1.05 deg
                    obj.Near = err >= 0.93 || (obj.Near && err >= 0.80);
                    if obj.Near, obj.NextAt = 1; elseif err >= 0.80, obj.NextAt = min(obj.NextAt, 5); end
                end
            end
        end

        function releaseImpl(obj)
            if ~isempty(obj.MbClient)
                try write(obj.MbClient, 'holdingregs', 41, 0, 'int16'); catch, end   % back to the free-running clock
                obj.MbClient = [];
            end
        end

        function num = getNumInputsImpl(~), num = 6; end
        function num = getNumOutputsImpl(~), num = 5; end
        function [o1,o2,o3,o4,o5] = getOutputSizeImpl(~)
            o1=[1 1]; o2=[1 1]; o3=[1 1]; o4=[1 1]; o5=[1 1];
        end
        function [o1,o2,o3,o4,o5] = getOutputDataTypeImpl(~)
            o1='double'; o2='double'; o3='double'; o4='double'; o5='double';
        end
        function [o1,o2,o3,o4,o5] = isOutputComplexImpl(~)
            o1=false; o2=false; o3=false; o4=false; o5=false;
        end
        function [o1,o2,o3,o4,o5] = isOutputFixedSizeImpl(~)
            o1=true; o2=true; o3=true; o4=true; o5=true;
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end
    end
end
