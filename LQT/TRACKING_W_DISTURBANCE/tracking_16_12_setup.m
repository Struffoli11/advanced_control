clear all; close all;
%param
T=50;
tstep=0.001;

n = 0:tstep:T;

%plant
F = [0 1; -1 0];
G = [0; 10];
D = [0; 2];
H = [1; 0];
L = H*[inv(H'*H)];

%initial conditions
x_pos = 0;
x_vel = 0;

%control
R=0.1;  
Rinv=inv(R);
Q=diag([10^9, 1]);

%ARE
P = are(F, G*Rinv*G', Q);

%simulation
SimOut = sim("tracking_16_12_model.slx");
figure
plot(SimOut.ref.time ,SimOut.ref.signals.values,'LineWidth',1.3)
hold on
plot(SimOut.x.time, SimOut.x.signals.values,'LineWidth',1.2)
grid on;
legend('Riferimento', 'Posizione');