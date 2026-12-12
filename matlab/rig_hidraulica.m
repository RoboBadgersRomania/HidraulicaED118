classdef rig_hidraulica < handle
%RIG_HIDRAULICA UDP link to the RPi for MATLAB scripts (no Simulink), with safety checks and a 10 Hz log.
%   o = rig_hidraulica();   y = o.pas(u, faza, prag);   f = o.salveaza('prefix', extra);
%
% - refuses to start if the RPi is not in MANUAL mode, has a latched STOP or is moving
%   (another client / Simulink is active); local port 5006 must be free;
% - soft stroke limits LIM_JOS / LIM_SUS (ruler cm): a command towards the limit becomes 0;
% - aborts (error) after 1 s of lost packets, 1 s of stale sensor, or 1.5 s with a non-zero
%   command but u_applied = 0 (e.g. STOP pressed on the web page);
% - u = 0 is sent when the object is deleted (normal end, error or Ctrl+C in a function).

properties (Constant)
    RPI     = "192.168.1.101";
    A       = 0.80688;        % ruler = A*sensor + B (same as creeaza_model_hidraulica.m)
    B       = -22.5008;
    Ts      = 0.1;
    LIM_JOS = 4.8;            % soft stroke limits, ruler cm (stroke 4 ... 19.5)
    LIM_SUS = 18.8;
    NMAX    = 30000;          % log length (50 min at 10 Hz)
end

properties (SetAccess = private)
    n = 0;                    % samples logged
    t; y; stale; u_cmd; u_apl; faza; rtt; prag
end

properties (Access = private)
    sock; t0; seq = 0; lipsa = 0; nstale = 0; nzero = 0;
end

methods
    function o = rig_hidraulica()
        s = webread("http://" + o.RPI + ":5000/state", weboptions('Timeout', 3));
        if ~strcmp(s.mod, 'MANUAL') || s.stop || s.u ~= 0
            error('rig_hidraulica:busy', ...
                  'RPi busy (mode %s, stop %d, u %d): stop Simulink / the other client first.', ...
                  s.mod, s.stop, s.u);
        end
        o.sock = udpport("datagram", "IPV4", "LocalPort", 5006, "Timeout", 0.2);
        z = nan(o.NMAX, 1);
        o.t = z; o.y = z; o.stale = z; o.u_cmd = z; o.u_apl = z; o.faza = z; o.rtt = z; o.prag = z;
        o.t0 = tic;
    end

    function y = ultim(o)
        % last measured position, sensor cm (NaN if none)
        if o.n == 0, y = NaN; else, y = o.y(o.n); end
    end

    function y = pas(o, u, faza, prag)
        % send one command, wait for the reply, log, keep the 10 Hz pace
        % prag: local stop threshold for the RPi (sensor cm), NaN or omitted = none
        if nargin < 3, faza = NaN; end
        if nargin < 4, prag = NaN; end
        r = o.A*o.ultim() + o.B;
        if (u > 0 && r > o.LIM_SUS) || (u < 0 && r < o.LIM_JOS)
            u = 0;                                   % soft stroke limit
        end
        k = o.n + 1; o.n = k; o.seq = o.seq + 1;
        flush(o.sock);                               % drop late replies
        t_tx = toc(o.t0);
        if isnan(prag)
            write(o.sock, [o.seq u], "double", o.RPI, 5005);
        else
            write(o.sock, [o.seq u prag], "double", o.RPI, 5005);
        end
        d = []; tw = tic;
        while isempty(d) && toc(tw) < 0.2            % wait up to 0.2 s for the matching reply
            if o.sock.NumDatagramsAvailable > 0
                p = read(o.sock, 1, "double");
                if p.Data(1) == o.seq, d = p.Data; end
            else
                pause(0.002);
            end
        end
        o.t(k) = t_tx; o.u_cmd(k) = u; o.faza(k) = faza; o.prag(k) = prag;
        if isempty(d)
            o.lipsa = o.lipsa + 1;
            if o.lipsa >= 10, error('rig_hidraulica:lost', 'No reply from the RPi for 1 s.'); end
        else
            o.lipsa = 0;
            o.y(k) = d(3); o.stale(k) = d(4); o.u_apl(k) = d(5); o.rtt(k) = toc(o.t0) - t_tx;
            if d(4), o.nstale = o.nstale + 1; else, o.nstale = 0; end
            if o.nstale >= 10, error('rig_hidraulica:stale', 'Sensor stale for 1 s.'); end
            if u ~= 0 && d(5) == 0, o.nzero = o.nzero + 1; else, o.nzero = 0; end
            if o.nzero >= 15
                error('rig_hidraulica:blocked', 'Command blocked by the RPi for 1.5 s (STOP active?).');
            end
            if d(4), o.y(k) = NaN; end
        end
        y = o.y(k);
        pause(max(0, k*o.Ts - toc(o.t0)));
    end

    function L = jurnal(o)
        % log trimmed to the samples taken; y also in ruler cm
        i = 1:o.n;
        L = struct('t', o.t(i), 'y', o.y(i), 'y_rigla', o.A*o.y(i) + o.B, 'stale', o.stale(i), ...
                   'u_cmd', o.u_cmd(i), 'u_apl', o.u_apl(i), 'faza', o.faza(i), 'rtt', o.rtt(i), 'prag', o.prag(i));
    end

    function f = salveaza(o, prefix, extra)
        % save the log (+ extra struct) in <repo>/jurnal/<prefix>_<timestamp>.mat
        d = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'jurnal');
        if ~isfolder(d), mkdir(d); end
        f = fullfile(d, sprintf('%s_%s.mat', prefix, datestr(now, 'yyyymmdd_HHMMSS'))); %#ok<TNOW1,DATST>
        rez = extra; rez.log = o.jurnal(); rez.A = o.A; rez.B = o.B; rez.Ts = o.Ts; %#ok<STRNU>
        save(f, 'rez');
    end

    function delete(o)
        if ~isempty(o.sock) && isvalid(o.sock)
            for k = 1:3
                try, write(o.sock, [0 0], "double", o.RPI, 5005); catch, end
                pause(0.05);
            end
            delete(o.sock);
        end
    end
end
end
