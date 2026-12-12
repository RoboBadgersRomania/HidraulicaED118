function [u, faza_out, prag] = regulator_mpc(r, y, stale)
% Finite-set MPC (command levels -1, -0.5, 0, +0.5, +1) + anchor. Units: sensor cm.
% Same interface as regulator.m. creeaza_model_hidraulica.m copies it into the MATLAB Function
% block when REGULATOR = 'regulator_mpc'.
%
% Every 0.1 s the identified model (model_hidraulica.m) is simulated for the plans
% "+-1 (60 Hz) for k1 samples, then +-0.5 (25 Hz) for k2 samples, then 0" towards the reference.
% Cost of a plan:  J = (y_final - r)^2 + (KAPPA*coast)^2 + RHO*duration
%   coast = distance covered after the stop is applied; its spread grows with the speed at the stop.
% The first command of the best plan is applied (receding horizon). When the best plan is
% "stop now", the anchor takes over: SETTLE (u = 0 for 1 s, median of the last 5 samples), then
% LOCKED, or a new MPC move if the error is above TOL (at most MAX_CORR times per reference).
% Phases (2nd output): 0 MPC, 1 SETTLE, 2 MPC correction, 3 LOCKED.

Ts = 0.1;
% ---- model (from model_hidraulica.m, identification of 12 Dec 2026)
TD        = 1;                               % dead time, samples
V         = [-6.878 -3.018 0 1.637 4.197];   % target speed for levels [-1 -0.5 0 +0.5 +1], sensor cm/s
A_ACC     = 1.000;                           % speed-up rate per sample
A_DEC_SUS = 0.673;                           % slow-down rate per sample, moving UP
A_DEC_JOS = 0.409;                           % slow-down rate per sample, moving DOWN
% ---- MPC
K1_MAX    = 60;                              % max samples at 60 Hz in a plan
K2_SET    = [0 1 2 3 4 5 6 8 10 12 15 20 25 30 40 50 60];   % candidate samples at 25 Hz
N_TAIL    = 30;                              % samples simulated after the stop is applied
KAPPA     = 0.25;                            % relative spread of the coast distance
RHO       = 0.01;                            % time cost, sensor cm^2 per second
% ---- anchor
N_SETTLE  = 10;  N_MED = 5;
TOL       = 0.5;                             % |e_med| <= TOL -> LOCKED (sensor cm, ~0.4 ruler cm)
MAX_CORR  = 2;
REVERS_N  = 5;                               % RPi reversal pause (0.5 s), mirrored here

persistent faza r_ant k n_corr buf hist v n_stop dir_ant
if isempty(faza)
    faza = 0; r_ant = NaN; k = 0; n_corr = 0; buf = zeros(1, N_MED);
    hist = zeros(1, 8); v = 0; n_stop = 100; dir_ant = 0;
end

if r ~= r_ant                                % new reference -> MPC
    faza = 0; r_ant = r; k = 0; n_corr = 0;
end
valid = ~stale && isfinite(y) && y >= 4 && y <= 90 && isfinite(r);

u = 0;
if valid
    if faza == 1                             % SETTLE
        k = k + 1;
        if k > N_SETTLE - N_MED
            buf(k - (N_SETTLE - N_MED)) = y;
        end
        if k >= N_SETTLE
            e_med = r - median(buf);
            if abs(e_med) <= TOL || n_corr >= MAX_CORR
                faza = 3;
            else
                faza = 2; n_corr = n_corr + 1;
            end
        end
    elseif faza == 0 || faza == 2            % MPC
        u = planifica(r, y, v, hist, TD, V, A_ACC, A_DEC_SUS, A_DEC_JOS, Ts, ...
                      K1_MAX, K2_SET, N_TAIL, KAPPA, RHO);
        if u == 0
            faza = 1; k = 0;                 % best plan: stop now -> SETTLE
        end
    end
elseif faza == 1
    k = 0;                                   % invalid data while settling: restart
end

% mirror the RPi reversal pause, so the model sees what is really applied
d = sign(u);
if d ~= 0 && d == -dir_ant && (hist(1) ~= 0 || n_stop < REVERS_N)
    u = 0; d = 0;
end
if d ~= 0
    dir_ant = d; n_stop = 0;
elseif hist(1) ~= 0
    n_stop = 0;
else
    n_stop = n_stop + 1;
end

% advance the model state with the command applied TD samples ago, then store u
v = vitezaUrm(v, V(round(2*hist(TD)) + 3), A_ACC, A_DEC_SUS, A_DEC_JOS);
hist(2:end) = hist(1:end-1); hist(1) = u;
faza_out = faza;
prag = NaN;                   % no local stop threshold for the RPi (see regulator.m)
end

% ======================================================================
function u = planifica(r, y, v, hist, TD, V, A_ACC, A_DEC_SUS, A_DEC_JOS, Ts, K1_MAX, K2_SET, N_TAIL, KAPPA, RHO)
% prefix: the commands already sent act during the next TD samples whatever the plan
yp = y; vp = v;
for j = 1:TD
    vp = vitezaUrm(vp, V(round(2*hist(TD - j + 1)) + 3), A_ACC, A_DEC_SUS, A_DEC_JOS);
    yp = yp + Ts*vp;
end
[y0, ~] = coada(yp, vp, V, A_ACC, A_DEC_SUS, A_DEC_JOS, Ts, N_TAIL);   % plan "stop now"
sens = sign(r - y0);
J_best = (y0 - r)^2;
u = 0;
if sens == 0, return; end
i1 = round(2*sens) + 3;   i05 = round(sens) + 3;                          % indices of +-1 and +-0.5
y1 = yp; v1 = vp;
for k1 = 0:K1_MAX
    if k1 > 0
        v1 = vitezaUrm(v1, V(i1), A_ACC, A_DEC_SUS, A_DEC_JOS);
        y1 = y1 + Ts*v1;
        if sens*(y1 - r) > 3, break; end      % already far past the reference
    end
    y2 = y1; v2 = v1; k2 = 0;
    for s = 1:numel(K2_SET)
        while k2 < K2_SET(s)
            v2 = vitezaUrm(v2, V(i05), A_ACC, A_DEC_SUS, A_DEC_JOS);
            y2 = y2 + Ts*v2; k2 = k2 + 1;
        end
        if k1 + k2 == 0, continue; end
        [yf, ~] = coada(y2, v2, V, A_ACC, A_DEC_SUS, A_DEC_JOS, Ts, N_TAIL);
        J = (yf - r)^2 + (KAPPA*(yf - y2))^2 + RHO*Ts*(k1 + k2);
        if J < J_best
            J_best = J;
            if k1 > 0, u = sens; else, u = 0.5*sens; end
        end
        if sens*(y2 - r) > 3, break; end
    end
end
end

function [yf, vf] = coada(y, v, V, A_ACC, A_DEC_SUS, A_DEC_JOS, Ts, N)
% level 0 applied: coast until the speed dies out
vf = v; yf = y;
for j = 1:N
    vf = vitezaUrm(vf, V(3), A_ACC, A_DEC_SUS, A_DEC_JOS);
    yf = yf + Ts*vf;
end
end

function v = vitezaUrm(v, vt, A_ACC, A_DEC_SUS, A_DEC_JOS)
% first-order speed response, same rule as model_hidraulica.m
if abs(vt) > abs(v) && sign(vt) ~= -sign(v)
    a = A_ACC;
elseif v >= 0
    a = A_DEC_SUS;
else
    a = A_DEC_JOS;
end
v = v + a*(vt - v);
end
