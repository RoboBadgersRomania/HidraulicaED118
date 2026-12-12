function rez = identifica_hidraulica(plan)
%IDENTIFICA_HIDRAULICA Open-loop pulse experiment for model identification (UDP, no Simulink).
%   rez = identifica_hidraulica()      runs the default pulse plan (~8 min)
%   rez = identifica_hidraulica(plan)  plan: N x 3 cell {start_ruler_cm, [levels], [durations_s]}
%
% For every pulse: move to the start position in closed loop (regulator.m), wait 1 s at rest,
% apply the command sequence, then u = 0 for 3 s. Logged at 10 Hz and saved in
% <repo>/jurnal/ident_<timestamp>.mat (git-ignored). Safety checks: see rig_hidraulica.m.
% Analyse with:  m = model_hidraulica(rez)

if nargin < 1, plan = planImplicit(); end
o = rig_hidraulica();

puls = struct('start', {}, 'nivele', {}, 'durate', {}, 'i0', {}, 'i_cmd', {}, 'i_stop', {}, 'i1', {});
for p = 1:size(plan, 1)
    [start, niv, dur] = plan{p, :};
    fprintf('Pulse %2d/%d: start %.1f cm, levels %s, durations %s s\n', ...
            p, size(plan, 1), start, mat2str(niv), mat2str(dur));
    mergiLa(o, start);
    i0 = o.n + 1;
    tine(o, 0, 1.0);                              % 1 s at rest before the pulse
    i_cmd = o.n + 1;
    for j = 1:numel(niv)
        tine(o, niv(j), dur(j));
    end
    i_stop = o.n + 1;
    tine(o, 0, 3.0);                              % settle
    puls(end+1) = struct('start', start, 'nivele', niv, 'durate', dur, ...
                         'i0', i0, 'i_cmd', i_cmd, 'i_stop', i_stop, 'i1', o.n); %#ok<AGROW>
end

rez.puls = puls;
f = o.salveaza('ident', rez);
rez = load(f); rez = rez.rez;
fprintf('Saved %s\n', f);
end

% ------------------------------------------------------------------ plan
function plan = planImplicit()
SUS0 = 6.5; JOS0 = 17.0;     % start positions (ruler cm) for UP / DOWN pulses
plan = cell(0, 3);
for d = [0.2 0.5 1 2 3], plan(end+1, :) = {SUS0, 0.5, d}; end          %#ok<AGROW>
for d = [0.2 0.5 1 2],   plan(end+1, :) = {SUS0, 1, d}; end            %#ok<AGROW>
for d = [0.2 0.5 1 2 3], plan(end+1, :) = {JOS0, -0.5, d}; end         %#ok<AGROW>
for d = [0.2 0.5 1 1.5], plan(end+1, :) = {JOS0, -1, d}; end           %#ok<AGROW>
plan(end+1, :) = {SUS0, [1 0.5], [1 2]};                               % 60 -> 25 Hz while moving
plan(end+1, :) = {JOS0, [-1 -0.5], [0.7 1.5]};
for d = [0.2 0.5]                                                      % repeat the short pulses
    plan(end+1, :) = {SUS0, 0.5, d}; plan(end+1, :) = {SUS0, 1, d};    %#ok<AGROW>
    plan(end+1, :) = {JOS0, -0.5, d}; plan(end+1, :) = {JOS0, -1, d};  %#ok<AGROW>
end
end

% ------------------------------------------------------------------ helpers
function mergiLa(o, tinta)
% closed loop to the start position with regulator.m (good enough, exact position not needed)
r = (tinta - o.B)/o.A;
regulator(NaN, 0, 1);                             % reset the controller (new reference)
k0 = o.n;
while true
    y = o.ultim();
    [u, faza] = regulator(r, y, isnan(y));
    o.pas(u, faza);
    if faza == 3 || (o.n - k0)*o.Ts > 30, break; end
end
end

function tine(o, u, durata)
for k = 1:round(durata/o.Ts)
    o.pas(u);
end
end
