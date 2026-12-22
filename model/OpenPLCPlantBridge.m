classdef OpenPLCPlantBridge < matlab.System
    % OpenPLCPlantBridge  Closed-loop SiL Modbus TCP bridge for solar_tracker_sil.slx
    % Implements docs/variable_map.md (%MW0..%MW9 Plant->PLC, %MW20..%MW36 PLC->Plant).
    % Uses MATLAB Industrial Communication Toolbox modbus('tcpip', ...).

    properties (Nontunable)
        Host        = '127.0.0.1'
        Port        = 502
        Timeout     = 2.0
        DaySel      = 0    % 0=Mar20, 1=Jun21, 2=Sep22, 3=Dec21
        AccelX      = 1    % 1..120 simulation time acceleration factor
        SlopeMode   = 1    % 0=Flat(0 deg), 1=Sloped(+10 deg)
        StartMin    = 420  % Initial simulated clock time-of-day [min] (default 07:00)
        CommStepSec = 0.20 % Simulated seconds between Modbus exchanges
        AutoResetCommOnStart = true % Clear pre-compile Plant Comm Loss latch once in setupImpl
    end

    properties (Access = private)
        MbClient
        HbCount
        SimMin
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.MbClient = modbus('tcpip', obj.Host, obj.Port, 'Timeout', obj.Timeout);
            obj.HbCount  = 1;
            obj.SimMin   = double(obj.StartMin);
            % If Simulink compile time (> 3 s) tripped pre-start Plant Comm Loss (bit 5 = 32),
            % optionally clear it cleanly once and wait through the 2 s START self-check.
            if obj.AutoResetCommOnStart
                dmin = mod(round(obj.SimMin * 10.0), 14400);
                % Until the first step the row does not move. Report it at 1x, so the PLC allows 5 real seconds
                % for the model to start before it sees a blocked row.
                th0  = evalin('base', 'theta_init_deg');
                for k = 1:4
                    obj.HbCount = mod(obj.HbCount, 29999) + 1;
                    write(obj.MbClient, 'holdingregs', 1, ...
                        [round(th0*100), 20, 100, 0, dmin, double(obj.DaySel), 1, double(obj.HbCount), double(obj.SlopeMode), 0], 'int16');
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
            % Increment heartbeat only while hb_enable > 0.5 (allows Plant Comm Loss fault test)
            if hb_enable > 0.5
                obj.HbCount = mod(obj.HbCount, 29999) + 1;
            end

            % Pack Plant -> PLC registers (%MW0..%MW9 -> 1-based addresses 1..10)
            lim_bits = double(lim_east > 0.5) + 2.0 * double(lim_west > 0.5);
            ds   = floor(obj.SimMin * 600.0 + 1e-6);   % clock in 0.1 s
            dmin = mod(floor(ds / 60), 14400);
            tx = [ ...
                round(incl_deg * 100.0), ...
                round(wind_ms * 10.0), ...
                round(curr_a * 100.0), ...
                lim_bits, ...
                dmin, ...
                double(obj.DaySel), ...
                double(obj.AccelX), ...
                double(obj.HbCount), ...
                double(obj.SlopeMode), ...
                mod(ds, 60) ...
            ];
            write(obj.MbClient, 'holdingregs', 1, tx, 'int16');

            % Read PLC -> Plant registers (%MW20..%MW26 -> 1-based addresses 21..27)
            rx = read(obj.MbClient, 'holdingregs', 21, 7, 'int16');
            plc_state      = double(rx(1));           % %MW20
            u_cmd          = double(rx(2)) / 1000.0;  % %MW21 (-1.0..+1.0)
            plc_target_deg = double(rx(3)) / 100.0;   % %MW22
            plc_starts     = double(rx(6));           % %MW25
            plc_alarms     = double(rx(7));           % %MW26

            % Advance simulated clock
            obj.SimMin = mod(obj.SimMin + obj.CommStepSec / 60.0, 1440.0);
        end

        function releaseImpl(obj)
            if ~isempty(obj.MbClient)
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
