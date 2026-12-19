classdef OpenPLCModbusTestBlock < matlab.System
    % OpenPLCModbusTestBlock  Minimal E0.3 Simulink <-> OpenPLC Modbus TCP bridge
    % Uses MATLAB Industrial Communication Toolbox (modbus).
    %
    % OpenPLC v4 Register Map for plc/e0_comm_test (1-based MATLAB addresses):
    %   17 (%MW0, 0-based 16): sim_in        (Simulink -> PLC, int16)
    %   18 (%MW1, 0-based 17): plc_out       (PLC -> Simulink/SCADA, int16)
    %   19 (%MW2, 0-based 18): scada_cmd     (SCADA -> PLC, int16)
    %   20 (%MW3, 0-based 19): cmd_to_sim    (PLC -> Simulink, int16)
    %   21 (%MW4, 0-based 20): plc_heartbeat (PLC alive counter, int16)

    properties (Nontunable)
        Host = '127.0.0.1'
        Port = 502
        BaseAddress = 17  % 1-based address for %MW0 (qwCount = 16)
        Timeout = 2.0
    end

    properties (Access = private)
        MbClient
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.MbClient = modbus('tcpip', obj.Host, obj.Port, 'Timeout', obj.Timeout);
        end

        function [plc_out, cmd_to_sim, plc_heartbeat] = stepImpl(obj, sim_in)
            val = double(round(sim_in));
            write(obj.MbClient, 'holdingregs', obj.BaseAddress, val, 'int16');
            regs = read(obj.MbClient, 'holdingregs', obj.BaseAddress + 1, 4, 'int16');
            plc_out       = double(regs(1));  % %MW1
            cmd_to_sim    = double(regs(3));  % %MW3
            plc_heartbeat = double(regs(4));  % %MW4
        end

        function releaseImpl(obj)
            if ~isempty(obj.MbClient)
                clear obj.MbClient;
                obj.MbClient = [];
            end
        end

        function num = getNumInputsImpl(~)
            num = 1;
        end

        function num = getNumOutputsImpl(~)
            num = 3;
        end

        function [o1, o2, o3] = getOutputSizeImpl(~)
            o1 = [1 1]; o2 = [1 1]; o3 = [1 1];
        end

        function [o1, o2, o3] = getOutputDataTypeImpl(~)
            o1 = 'double'; o2 = 'double'; o3 = 'double';
        end

        function [o1, o2, o3] = isOutputComplexImpl(~)
            o1 = false; o2 = false; o3 = false;
        end

        function [o1, o2, o3] = isOutputFixedSizeImpl(~)
            o1 = true; o2 = true; o3 = true;
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end
    end
end
