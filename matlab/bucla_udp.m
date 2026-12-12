function rez = bucla_udp(ctrl, refs, durata, oprire_locala)
%BUCLA_UDP Closed loop over UDP without Simulink, with the same controller code as the model.
%   rez = bucla_udp('regulator',     [6 15 10 15 6], 20)
%   rez = bucla_udp('regulator_mpc', [6 15 10 15 6], 20)
%   ctrl: controller function name, [u, faza] = ctrl(r_sensor, y_sensor, stale)
%   refs: references in ruler cm, each held for durata seconds.
%   oprire_locala: send the controller's local stop threshold (3rd output) to the RPi
%   (default true; false = stop decided only by the 10 Hz loop, as before).
%
% Prints, for every step, the final position (median of the last 1 s), the error, the time
% until LOCKED (faza = 3) and the number of corrections. The log is saved in
% <repo>/jurnal/bucla_<ctrl>_<timestamp>.mat. Safety checks: see rig_hidraulica.m.

if nargin < 3, durata = 20; end
if nargin < 4, oprire_locala = true; end
fc = str2func(ctrl);
o = rig_hidraulica();
fc(NaN, 0, 1);                                    % reset the controller state

pasi = struct('ref', {}, 'i0', {}, 'i1', {}, 'final', {}, 'err', {}, 't_lock', {}, 'n_corr', {}, 'depasire', {});
fprintf('\n%s (local stop %d)\n  ref | final | error | t_lock | corr | overshoot  (ruler cm, s)\n', ctrl, oprire_locala);
for s = 1:numel(refs)
    r = (refs(s) - o.B)/o.A;
    i0 = o.n + 1;
    for k = 1:round(durata/o.Ts)
        y = o.ultim();
        [u, faza, prag] = fc(r, y, isnan(y));
        if ~oprire_locala, prag = NaN; end
        o.pas(u, faza, prag);
    end
    i1 = o.n;
    L = o.jurnal();
    yr = L.y_rigla(i0:i1);
    final = median(yr(end-9:end), 'omitnan');
    fz = L.faza(i0:i1);
    t_lock = find(fz == 3, 1)*o.Ts; if isempty(t_lock), t_lock = NaN; end
    n_corr = sum(diff([0; fz == 2]) == 1);
    y_start = median(L.y_rigla(max(1, i0-5):i0), 'omitnan');
    if refs(s) >= y_start, dep = max(yr) - refs(s); else, dep = refs(s) - min(yr); end
    pasi(s) = struct('ref', refs(s), 'i0', i0, 'i1', i1, 'final', final, 'err', final - refs(s), ...
                     't_lock', t_lock, 'n_corr', n_corr, 'depasire', max(dep, 0));
    fprintf(' %4.1f | %5.2f | %+5.2f | %6.1f | %4d | %5.2f\n', refs(s), final, final - refs(s), ...
            t_lock, n_corr, max(dep, 0));
end
rez.ctrl = ctrl; rez.refs = refs; rez.durata = durata; rez.oprire_locala = oprire_locala; rez.pasi = pasi;
f = o.salveaza(['bucla_' ctrl], rez);
fprintf('Saved %s\n', f);
rez.log = o.jurnal();
end
