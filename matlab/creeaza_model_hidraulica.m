%% creeaza_model_hidraulica.m
% Genereaza "reglare_hidraulica.slx": reglare pozitie piston (PID bang-bang + ancora), UDP cu RPi.
% Rulare din folderul dorit:  >> creeaza_model_hidraulica

mdl = 'reglare_hidraulica';
RPI = '192.168.1.101';
Ts  = 0.1;
A   = 0.71429;  B = -21.71429;   % rigla = A*senzor + B
REF_INITIAL = 10;                % cm pe rigla (cursa masurata: ~3.5 ... 18 cm)

% ---------------- model nou ----------------
if bdIsLoaded(mdl), close_system(mdl, 0); end
if isfile([mdl '.slx']), delete([mdl '.slx']); end
new_system(mdl);
open_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
               'FixedStep', num2str(Ts), 'StopTime', 'inf');
seteaza(mdl, 'EnablePacing', 'on');
seteaza(mdl, 'PacingRate', '1');

% ---------------- UDP (Instrument Control Toolbox) ----------------
load_system('instrumentlib');
rx = [mdl '/UDP Receive'];
tx = [mdl '/UDP Send'];
add_block(gaseste('UDP Receive'), rx, 'Position', [30 200 150 260]);
add_block(gaseste('UDP Send'),    tx, 'Position', [1000 40 1120 90]);

seteaza(rx, 'EnableBlockingMode', 'off');
seteaza(rx, 'LocalAddress', '0.0.0.0');
seteaza(rx, 'LocalPort', '5006');
seteaza(rx, 'Host', RPI);
seteaza(rx, 'Port', '5005');
seteaza(rx, 'GetLatestData', 'on');
seteaza(rx, 'DataSize', '[5 1]');
alege(rx, 'DataType', 'double');
alege(rx, 'ByteOrder', 'little');
seteaza(rx, 'SampleTime', num2str(Ts));

seteaza(tx, 'LocalAddress', '0.0.0.0');
seteaza(tx, 'Host', RPI);
seteaza(tx, 'Port', '5005');
alege(tx, 'ByteOrder', 'little');
seteaza(tx, 'EnableBlockingMode', 'off');

% ---------------- blocuri ----------------
bloc(mdl, 'simulink/Signal Routing/Demux', 'Demux', [200 190 205 290], 'Outputs', '5');
bloc(mdl, 'simulink/Sinks/Terminator', 'T_seq',    [250 180 265 195]);
bloc(mdl, 'simulink/Sinks/Terminator', 'T_t',      [250 205 265 220]);
bloc(mdl, 'simulink/Sinks/Terminator', 'T_status', [200 300 215 315]);

bloc(mdl, 'simulink/Sources/Constant', 'Referinta', [30 40 90 70], 'Value', num2str(REF_INITIAL));
bloc(mdl, 'simulink/Math Operations/Bias', 'r_bias', [130 40 180 70], 'Bias', num2str(-B, 10));
bloc(mdl, 'simulink/Math Operations/Gain', 'r_gain', [220 40 270 70], 'Gain', num2str(1/A, 10));

bloc(mdl, 'simulink/User-Defined Functions/MATLAB Function', 'Regulator', [520 60 680 160]);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Regulator']);
ch.Script = codRegulator();

bloc(mdl, 'simulink/Math Operations/Gain', 'y_gain', [300 300 350 330], 'Gain', num2str(A, 10));
bloc(mdl, 'simulink/Math Operations/Bias', 'y_bias', [380 300 430 330], 'Bias', num2str(B, 10));
bloc(mdl, 'simulink/Sinks/Display', 'y_rigla', [480 300 570 330]);

bloc(mdl, 'simulink/Sources/Digital Clock', 'Ceas', [720 20 760 50], 'SampleTime', num2str(Ts));
bloc(mdl, 'simulink/Math Operations/Gain', 'seq_gain', [790 20 830 50], 'Gain', num2str(1/Ts));
bloc(mdl, 'simulink/Math Operations/Rounding Function', 'seq_round', [860 20 900 50], 'Operator', 'round');
bloc(mdl, 'simulink/Signal Routing/Mux', 'Mux_tx', [950 30 955 100], 'Inputs', '2');

bloc(mdl, 'simulink/Signal Routing/Mux', 'Mux_ry', [620 280 625 330], 'Inputs', '2');
bloc(mdl, 'simulink/Signal Routing/Mux', 'Mux_u',  [760 200 765 250], 'Inputs', '2');
bloc(mdl, 'simulink/Sinks/Scope', 'Scope', [860 220 900 300], 'NumInputPorts', '3');
bloc(mdl, 'simulink/Signal Routing/Mux', 'Mux_log', [760 360 765 480], 'Inputs', '6');
bloc(mdl, 'simulink/Sinks/To Workspace', 'Jurnal', [820 400 900 440], ...
     'VariableName', 'jurnal', 'SaveFormat', 'Timeseries');

% ---------------- legaturi ----------------
L = { 'UDP Receive/1','Demux/1';   'UDP Receive/2','T_status/1';
      'Demux/1','T_seq/1';         'Demux/2','T_t/1';
      'Demux/3','Regulator/2';     'Demux/4','Regulator/3';
      'Referinta/1','r_bias/1';    'r_bias/1','r_gain/1';    'r_gain/1','Regulator/1';
      'Demux/3','y_gain/1';        'y_gain/1','y_bias/1';    'y_bias/1','y_rigla/1';
      'Referinta/1','Mux_ry/1';    'y_bias/1','Mux_ry/2';    'Mux_ry/1','Scope/1';
      'Regulator/1','Mux_u/1';     'Demux/5','Mux_u/2';      'Mux_u/1','Scope/2';
      'Regulator/2','Scope/3';
      'Ceas/1','seq_gain/1';       'seq_gain/1','seq_round/1';
      'seq_round/1','Mux_tx/1';    'Regulator/1','Mux_tx/2'; 'Mux_tx/1','UDP Send/1';
      'r_gain/1','Mux_log/1';      'Demux/3','Mux_log/2';    'Regulator/1','Mux_log/3';
      'Demux/5','Mux_log/4';       'Regulator/2','Mux_log/5'; 'Demux/4','Mux_log/6';
      'Mux_log/1','Jurnal/1' };
for k = 1:size(L, 1)
    try
        add_line(mdl, L{k,1}, L{k,2}, 'autorouting', 'smart');
    catch err
        warning('Legatura %s -> %s: %s', L{k,1}, L{k,2}, err.message);
    end
end

save_system(mdl);
fprintf('\nModel "%s.slx" creat.\n', mdl);
fprintf('Referinta: dublu-click pe blocul Referinta (cm pe rigla), se poate schimba in timpul rularii.\n');
fprintf('Jurnal dupa oprire: analiza_jurnal  [r_s y u u_aplicat locked stale]\n\n');

% =================== functii ajutatoare ===================
function bloc(mdl, sursa, nume, poz, varargin)
    add_block(sursa, [mdl '/' nume], 'Position', poz);
    for i = 1:2:numel(varargin)
        seteaza([mdl '/' nume], varargin{i}, varargin{i+1});
    end
end

function cale = gaseste(nume)
    c = find_system('instrumentlib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', nume);
    if isempty(c)
        error('Nu gasesc blocul "%s". Verifica Instrument Control Toolbox:  ver instrument', nume);
    end
    [~, i] = min(cellfun(@length, c));
    cale = c{i};
end

function seteaza(blk, param, val)
    try
        set_param(blk, param, val);
    catch err
        warning('Nu am putut seta %s = %s pe %s: %s', param, val, blk, err.message);
    end
end

function alege(blk, param, cauta)
    % alege optiunea din lista blocului care contine textul cautat (ex. 'little' -> 'little-endian')
    try
        dp = get_param(blk, 'DialogParameters');
        opt = {};
        if isfield(dp, param) && isfield(dp.(param), 'Enum'), opt = dp.(param).Enum; end
        i = find(contains(lower(string(opt)), lower(cauta)), 1);
        if isempty(i)
            set_param(blk, param, cauta);
        else
            set_param(blk, param, opt{i});
        end
    catch err
        warning('Nu am putut seta %s ~ %s pe %s: %s', param, cauta, blk, err.message);
    end
end

function s = codRegulator()
s = strjoin({
'function [u, locked_out] = regulator(r, y, stale)'
'% PID cu comanda {-1,0,+1} + ancora FREE/LOCKED. Unitati: cm senzor.'
'Kp = 0.3083; Ki = 0.2270; Kd = 0.0460; Ts = 0.1;'
'PRAG_LOCK = 0.4;   % |e| sub prag -> LOCKED'
'PRAG_U    = 0.1;   % prag cuantizare comanda'
'SEMN      = 1;     % SUS creste distanta (verificat experimental)'
'I_MAX     = 1;     % anti-windup'
''
'persistent I e_ant r_ant locked fara_istoric'
'if isempty(I)'
'    I = 0; e_ant = 0; r_ant = NaN; locked = false; fara_istoric = true;'
'end'
''
'valid = ~stale && isfinite(y) && y >= 4 && y <= 90;   % inainte de primul pachet y = 0'
'e = SEMN*(r - y);'
'if r ~= r_ant                 % referinta noua -> FREE'
'    locked = false; I = 0; r_ant = r; fara_istoric = true;'
'end'
''
'if ~valid'
'    u = 0; fara_istoric = true;'
'else'
'    if fara_istoric           % fara salt pe derivativ la prima masura valida'
'        e_ant = e; fara_istoric = false;'
'    end'
'    if locked'
'        u = 0; I = 0;'
'    elseif abs(e) <= PRAG_LOCK'
'        locked = true; u = 0; I = 0;'
'    else'
'        I = max(min(I + Ki*Ts*e, I_MAX), -I_MAX);'
'        v = Kp*e + I + Kd*(e - e_ant)/Ts;'
'        u = double(v > PRAG_U) - double(v < -PRAG_U);'
'    end'
'    e_ant = e;'
'end'
'locked_out = double(locked);'
}, newline);
end
