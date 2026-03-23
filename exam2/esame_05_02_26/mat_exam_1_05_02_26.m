clear;
close all;

%parametri simulazione
T=50;
t_step=0.01;

%matrici dinamica del sistema

F=[0 1; 0 1];
G=[0 ; 1];
D=[0 ; 1];

d=2;
H=[1 ;0];

L=H*inv(H'*H);

%matrice dinamica sistema di riferimento

A=[0 1; -1 -1];
B=[0; 1];
C=[1 ; 0];
r=1;
%matrici funzione di costo
Q=[10  0;  0  0];
R=0.1;
Rinv= inv(R);

%matrici sistema complementare
Fh=[F  zeros(2,2);
    zeros(2,2)  A];
Gh=[G;zeros(2,1)];

Dh=[D; zeros(2,1)];

gam=[zeros(2,1); B];

%matrice funzione di costo complementare
Qh=[Q  -Q*L*C';   -C*L'*Q   C*L'*Q*L*C'];


%calcolo equazione algebrica di riccati
Ph=are(Fh, Gh*Rinv*Gh',Qh);

util=-d;
b=inv(Fh' - Ph*Gh*Rinv*Gh')*(-Ph*Gh*util -Ph*Dh*d- Ph*gam*r);

%system simuletio_1 with utilde constant as its final value
out=sim("sim_exam_1_05_02_26.slx");

%plot result
plot(out.y.time, out.y.signals.values, "red");
hold on;
plot(out.y_ref.time, out.y_ref.signals.values, "green");
hold off;

figure;
plot(out.u.time, out.u.signals.values, "blue");


%system simuletio_1 with utilde calculated from transfer function
out=sim("sim2_exam_1_05_02_26.slx");

figure;
plot(out.y.time, out.y.signals.values, "red", 'LineWidth', 1.2);
hold on;
plot(out.y_ref.time, out.y_ref.signals.values, "green", 'LineWidth', 1.2);
hold off;
grid on;
title('System Response with Dynamic \tilde{u}');
xlabel('Time [s]');
ylabel('Amplitude');
legend('System Output (y)', 'Reference Signal (y_{ref})', 'Location', 'best');

% Plot control effort
figure;
plot(out.u.time, out.u.signals.values, "blue", 'LineWidth', 1.2);
grid on;
title('Control Effort with Dynamic \tilde{u}');
xlabel('Time [s]');
ylabel('Control Input (u)');
legend('Control Effort (u)', 'Location', 'best');

















