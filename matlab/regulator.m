function [u, faza_out, prag] = regulator(r, y, stale)
% PID cu comanda {-1,-0.5,0,+0.5,+1} + ancora FREE/SETTLE/CORRECT/LOCKED. Unitati: cm senzor.
% |u| = 1 -> 60 Hz, |u| = 0.5 -> 11 Hz (releul de viteza de pe RPi).
% Codul e copiat in blocul MATLAB Function de creeaza_model_hidraulica.m.
% prag: local stop threshold sent to the RPi (sensor cm, NaN = none): the RPi stops by itself at the
% first sensor value at/past it (~22 Hz), up to 0.1 s before this 10 Hz loop would. Assumes SEMN = 1.
Kp = 0.3083; Ki = 0.2270; Kd = 0.0460; Ts = 0.1;
PRAG_LOCK = 0.2;   % |e| sub prag -> LOCKED
PRAG_U    = 0.1;   % prag cuantizare comanda
SEMN      = 1;     % SUS creste distanta (verificat experimental)
I_MAX     = 1;     % anti-windup
ZONA_SUS  = 3.7;   % sensor cm (~3 ruler cm): below it, UP at 11 Hz
ZONA_JOS  = 9.0;   % sensor cm (~7 ruler cm): below it, DOWN at 11 Hz (the pump needs ~1 s to slow down)

% Anchor with post-stop correction. Phases: 0 FREE, 1 SETTLE, 2 CORRECT, 3 LOCKED.
N_SETTLE    = 10;   % samples at u = 0 before measuring (1 s: dead time + slide)
N_MED       = 5;    % last samples of SETTLE used for the median position
TOL         = 0.8;  % |e_med| <= TOL -> LOCKED (sensor cm, ~0.65 ruler cm; a correction move is ~0.5-1 ruler cm)
MAX_CORR    = 2;    % max correction moves per reference, then LOCKED anyway
N_PULS      = 2;    % minimum correction move (samples at 11 Hz)
N_CORR_MAX  = 50;   % correction timeout (5 s)
ANTICIP_SUS = 0.3;  % early stop when moving UP: stop when e <= this (slide after stop, sensor cm)
ANTICIP_JOS = 0.3;  % early stop when moving DOWN (sensor cm), tuned with the pump at 11 Hz at rest
ZONA_OPRIT  = 0.8;  % FREE, slow, |e| below this (sensor cm) for N_OPRIT samples -> SETTLE: the RPi has already
N_OPRIT     = 12;   % stopped at prag on a noisy value that this 10 Hz loop did not see (it would wait in FREE)

persistent I e_ant r_ant faza fara_istoric lent k n_corr sens buf
if isempty(I)
    I = 0; e_ant = 0; r_ant = NaN; faza = 0; fara_istoric = true; lent = false;
    k = 0; n_corr = 0; sens = 0; buf = zeros(1, N_MED);
end

valid = ~stale && isfinite(y) && y >= 4 && y <= 90;   % inainte de primul pachet y = 0
prag = NaN;
e = SEMN*(r - y);
if r ~= r_ant                 % referinta noua -> FREE
    faza = 0; I = 0; r_ant = r; fara_istoric = true; lent = false; k = 0; n_corr = 0;
end

if ~valid
    u = 0; fara_istoric = true;
    if faza == 1              % invalid data while settling: restart the settling time
        k = 0;
    end
else
    if fara_istoric           % fara salt pe derivativ la prima masura valida
        e_ant = e; fara_istoric = false;
    end
    if faza == 0 && lent && abs(e) <= ZONA_OPRIT
        k = k + 1;            % samples spent near the reference in FREE (stopped by the RPi?)
    elseif faza == 0
        k = 0;
    end
    if faza == 3              % LOCKED: hold until a new reference
        u = 0; I = 0;
    elseif faza == 1          % SETTLE: wait, then take the median of the last N_MED samples
        u = 0; k = k + 1;
        if k > N_SETTLE - N_MED
            buf(k - (N_SETTLE - N_MED)) = y;
        end
        if k >= N_SETTLE
            e_med = SEMN*(r - median(buf));
            if abs(e_med) <= TOL || n_corr >= MAX_CORR
                faza = 3;
            else
                faza = 2; k = 0; n_corr = n_corr + 1; sens = sign(e_med);
            end
        end
    elseif faza == 2          % CORRECT: 11 Hz towards the reference (sens > 0 = SUS)
        k = k + 1;
        if sens > 0
            ant = ANTICIP_SUS;
        else
            ant = ANTICIP_JOS;
        end
        if (k > N_PULS && sens*e <= ant) || k > N_CORR_MAX
            u = 0; faza = 1; k = 0;
        else
            u = 0.5*sens;
            if k >= N_PULS        % the next sample may stop: allow the RPi to stop earlier
                prag = r - sens*ant;
            end
        end
    elseif abs(e) <= PRAG_LOCK || (e > 0 && e <= ANTICIP_SUS) || (e < 0 && -e <= ANTICIP_JOS) || k >= N_OPRIT
        % FREE -> SETTLE, early by the expected slide for the direction (e < 0 = DOWN)
        faza = 1; k = 0; u = 0; I = 0; lent = false;
    else
        if sign(e) ~= sign(e_ant)         % depasire: integratorul nu mai impinge in sensul vechi
            I = 0;
        end
        I = max(min(I + Ki*Ts*e, I_MAX), -I_MAX);
        v = Kp*e + I + Kd*(e - e_ant)/Ts;
        u = double(v > PRAG_U) - double(v < -PRAG_U);
        % apropiere lenta: u > 0 = SUS fizic, u < 0 = JOS fizic
        if (u > 0 && abs(e) < ZONA_SUS) || (u < 0 && abs(e) < ZONA_JOS)
            lent = true;
        end
        % slow mode is latched: it stays on (even after an overshoot) until the
        % anchor locks or the reference changes, so noise cannot toggle 60/11 Hz
        if lent
            u = 0.5*u;
        end
        if u > 0                  % same stop conditions as the FREE -> SETTLE test above
            prag = r - max(ANTICIP_SUS, PRAG_LOCK);
        elseif u < 0
            prag = r + max(ANTICIP_JOS, PRAG_LOCK);
        end
    end
    e_ant = e;
end
faza_out = faza;
