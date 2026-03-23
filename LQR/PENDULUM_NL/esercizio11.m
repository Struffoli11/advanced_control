%% Parametri
T = 20;
tstep = 0.001;

M = 1;
L = 0.1;
g = 9.81;
x1r = 180;
x2r = 0;
x_eq=[x1r; x2r];
u_eq = 0;
F = [0 1; -(g/L) 0];
G = [0; 1/(M*L^2)];
Q = diag([1, 100]);
R = 100;
Rinv = inv(R);
S= diag([10^6, 1]);

P_0=S;
P = sim("Riccati_P")
P.P.signals.values=flip(P.P.signals.values,3);%backward -> Forward
sim("pendulum22.slx");