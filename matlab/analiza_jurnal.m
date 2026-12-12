%% analiza_jurnal.m - grafic dupa o rulare a modelului reglare_hidraulica
% Necesita variabila "out" din workspace (iesirea simularii).
A = 0.80688; B = -22.5008;     % same calibration as creeaza_model_hidraulica.m and hidraulica.py
d = out.jurnal.Data;  t = out.jurnal.Time;     % [r_s y u u_apl faza stale]
subplot(3,1,1); plot(t, A*d(:,1)+B, t, A*d(:,2)+B); grid on; legend('r','y'); ylabel('cm rigla')
subplot(3,1,2); stairs(t, d(:,3:4));                grid on; legend('u','u aplicat')
subplot(3,1,3); stairs(t, d(:,5));                  grid on; ylabel('faza (0 FREE..3 LOCKED)'); xlabel('t [s]')
