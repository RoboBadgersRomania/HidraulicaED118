%% test_hidraulica.m - test bucla deschisa prin UDP cu RPi
rpi = "192.168.1.101";
Ts  = 0.1;
N   = 200;                                   % 20 s

cmd = zeros(N,1);
cmd(11:60)   =  1;                           % SUS 5 s
cmd(101:150) = -1;                           % JOS 5 s

u = udpport("datagram","IPV4","LocalPort",5006,"Timeout",0.2);
curatare = onCleanup(@() oprire(u, rpi));   % la final sau Ctrl+C -> u = 0

jurnal = nan(N,7);    % [seq t_rpi y stale u_aplicat t_pc rtt]
t0 = tic;
for k = 1:N
    t_tx = toc(t0);
    write(u, [k cmd(k)], "double", rpi, 5005);
    d = read(u, 1, "double");
    if ~isempty(d)
        jurnal(k,:) = [d.Data(:)' t_tx toc(t0)-t_tx];
    end
    pause(max(0, k*Ts - toc(t0)));
end

t = jurnal(:,6);
subplot(2,1,1); plot(t, jurnal(:,3), '.-'); grid on; ylabel('y [cm senzor]')
subplot(2,1,2); stairs(t, jurnal(:,5));     grid on; ylabel('u aplicat'); xlabel('t [s]')
fprintf('RTT: medie %.1f ms, max %.1f ms, pierdute %d/%d\n', ...
    1e3*mean(jurnal(:,7),'omitnan'), 1e3*max(jurnal(:,7)), sum(isnan(jurnal(:,1))), N);
clear curatare u   % onCleanup sends u = 0; frees local port 5006 for Simulink

function oprire(u, rpi)
    write(u, [0 0], "double", rpi, 5005);
    clear u
end
