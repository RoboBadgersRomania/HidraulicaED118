function m = model_hidraulica(rez)
%MODEL_HIDRAULICA Grey-box model identified from an identifica_hidraulica run.
%   m = model_hidraulica(rez)   rez: output of identifica_hidraulica (or the struct saved in jurnal/ident_*.mat)
%
% Model (sensor cm, Ts = 0.1 s), the same equations as in regulator_mpc.m:
%   level(k) = u(k - Td)                      applied level after a dead time of Td samples
%   v_t      = V(level)                       target speed of the level (+0.5, +1, -0.5, -1; 0 -> 0)
%   v(k+1)   = v(k) + a*(v_t - v(k))          a = A_ACC when speeding up, A_DEC_SUS / A_DEC_JOS when
%                                             slowing down (by the direction of motion)
%   y(k+1)   = y(k) + Ts*v(k)
% Prints a per-pulse table (measured vs model) and the parameter lines for regulator_mpc.m.

Ts = rez.Ts; L = rez.log; P = rez.puls;
u = L.u_apl; u(isnan(u)) = 0;
y = L.y;

% ---------------- fit: integer dead time by grid search, the rest with fminsearch
best = struct('J', inf);
opt = optimset('MaxFunEvals', 6000, 'MaxIter', 6000, 'TolX', 1e-6, 'TolFun', 1e-8, 'Display', 'off');
for Td = 1:8
    p0 = [0.7 4 -1.5 -8 0 0 0];                       % V+0.5 V+1 V-0.5 V-1 logit(a_acc a_dec_sus a_dec_jos)
    f = @(p) costModel(p, Td, P, u, y, Ts);
    [p, J] = fminsearch(f, p0, opt);
    [p, J] = fminsearch(f, p, opt);                   % restart once
    if J < best.J, best = struct('J', J, 'p', p, 'Td', Td); end
end
m = parametri(best.p, best.Td, Ts);
m.rms = sqrt(best.J / nrEsantioane(P));

% ---------------- per-pulse table
fprintf('\n Pulse | levels      | durations | start | D meas | D model | slide meas | slide model  (sensor cm)\n');
for i = 1:numel(P)
    [ys, ~] = simPuls(m, P(i), u, y, Ts);
    k = P(i).i0:P(i).i1;
    y0 = median(y(P(i).i0:P(i).i_cmd-1), 'omitnan');
    yend = median(y(P(i).i1-9:P(i).i1), 'omitnan');
    ystop = median(y(P(i).i_stop-1:P(i).i_stop+1), 'omitnan');
    jstop = P(i).i_stop - P(i).i0 + 1;
    fprintf(' %5d | %-11s | %-9s | %5.1f | %+6.2f | %+7.2f | %+10.2f | %+11.2f\n', i, ...
            mat2str(P(i).nivele), mat2str(P(i).durate), rez.A*y0 + rez.B, yend - y0, ys(end) - ys(1), ...
            yend - ystop, ys(end) - ys(jstop));
    m.D_meas(i) = yend - y0; m.D_model(i) = ys(end) - ys(1); %#ok<AGROW>
    m.puls_y{i} = y(k); m.puls_sim{i} = ys; %#ok<AGROW>
end
fprintf('\nTd = %d samples (%.1f s), rms fit error %.3f sensor cm\n', m.Td, m.Td*Ts, m.rms);
fprintf('Final displacement error: rms %.3f, max %.3f sensor cm\n', ...
        sqrt(mean((m.D_meas - m.D_model).^2)), max(abs(m.D_meas - m.D_model)));
fprintf('\nParameters for regulator_mpc.m:\n');
fprintf('TD = %d; V_P05 = %.3f; V_P1 = %.3f; V_M05 = %.3f; V_M1 = %.3f;\n', m.Td, m.V(4), m.V(5), m.V(2), m.V(1));
fprintf('A_ACC = %.3f; A_DEC_SUS = %.3f; A_DEC_JOS = %.3f;\n', m.a_acc, m.a_dec_sus, m.a_dec_jos);
end

% ======================================================================
function m = parametri(p, Td, Ts)
sig = @(x) 1./(1 + exp(-x));
m.Td = Td; m.Ts = Ts;
m.V = [p(4) p(3) 0 p(1) p(2)];                    % speeds for levels [-1 -0.5 0 +0.5 +1], sensor cm/s
m.a_acc = sig(p(5)); m.a_dec_sus = sig(p(6)); m.a_dec_jos = sig(p(7));
end

function J = costModel(p, Td, P, u, y, Ts)
m = parametri(p, Td, Ts);
J = 0;
for i = 1:numel(P)
    [ys, ym] = simPuls(m, P(i), u, y, Ts);
    e = ys - ym; e(isnan(e)) = 0;
    J = J + sum(e.^2);
end
end

function n = nrEsantioane(P)
n = 0;
for i = 1:numel(P), n = n + P(i).i1 - P(i).i0 + 1; end
end

function [ys, ym] = simPuls(m, Pi, u, y, Ts)
% simulate one pulse from rest, starting at the median position before the command
k = Pi.i0:Pi.i1;
ym = y(k);
ys = zeros(size(ym));
ys(1) = median(y(Pi.i0:Pi.i_cmd-1), 'omitnan');
v = 0;
for j = 1:numel(k) - 1
    jj = k(j) - m.Td;
    if jj >= Pi.i0, lvl = u(jj); else, lvl = 0; end
    vt = m.V(round(2*lvl) + 3);
    if abs(vt) > abs(v) && sign(vt) ~= -sign(v)
        a = m.a_acc;
    elseif v >= 0
        a = m.a_dec_sus;
    else
        a = m.a_dec_jos;
    end
    v = v + a*(vt - v);
    ys(j+1) = ys(j) + Ts*v;
end
end
