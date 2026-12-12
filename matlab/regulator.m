function [u, locked_out] = regulator(r, y, stale)
% PID cu comanda {-1,-0.5,0,+0.5,+1} + ancora FREE/LOCKED. Unitati: cm senzor.
% |u| = 1 -> 60 Hz, |u| = 0.5 -> 25 Hz (releul de viteza de pe RPi).
% Codul e copiat in blocul MATLAB Function de creeaza_model_hidraulica.m.
Kp = 0.3083; Ki = 0.2270; Kd = 0.0460; Ts = 0.1;
PRAG_LOCK = 0.4;   % |e| sub prag -> LOCKED
PRAG_U    = 0.1;   % prag cuantizare comanda
SEMN      = 1;     % SUS creste distanta (verificat experimental)
I_MAX     = 1;     % anti-windup
ZONA_SUS  = 1.4;   % cm senzor (~1 cm rigla): sub ea, urcare pe 25 Hz
ZONA_JOS  = 2.8;   % cm senzor (~2 cm rigla): sub ea, coborare pe 25 Hz (60 Hz aluneca ~1.4 cm rigla)

persistent I e_ant r_ant locked fara_istoric lent
if isempty(I)
    I = 0; e_ant = 0; r_ant = NaN; locked = false; fara_istoric = true; lent = false;
end

valid = ~stale && isfinite(y) && y >= 4 && y <= 90;   % inainte de primul pachet y = 0
e = SEMN*(r - y);
if r ~= r_ant                 % referinta noua -> FREE
    locked = false; I = 0; r_ant = r; fara_istoric = true; lent = false;
end

if ~valid
    u = 0; fara_istoric = true;
else
    if fara_istoric           % fara salt pe derivativ la prima masura valida
        e_ant = e; fara_istoric = false;
    end
    if locked
        u = 0; I = 0;
    elseif abs(e) <= PRAG_LOCK
        locked = true; u = 0; I = 0; lent = false;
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
        % anchor locks or the reference changes, so noise cannot toggle 60/25 Hz
        if lent
            u = 0.5*u;
        end
    end
    e_ant = e;
end
locked_out = double(locked);
