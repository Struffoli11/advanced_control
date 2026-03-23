%% Parameters
T = 20;
tstep = 0.01;
m1 = 2; %mass of first cart
m2 = 1; %mass of second cart
k1 = 1; %stiffness of first string
k2 = 0.5; %stiffness of second string
b = 0.1; %damping coefficient

%initial state
x1_0 = -1;
x2_0 = 0;
x3_0 = -2;
x4_0 = 0;

%dynamics matrix
F = [0 1 0 0; 
    -(k1+k2)/m1 -b/m1 k2/m1 0;
     0 0 0 1;
     k2/m2 0 -k2/m2 -b/m2];

%input matrix
G = [0; 0; 0; 1];

%State Weighting matrix
Q = [1e2 0 0 0; 0 100 0 0; 0 0 1e2 0; 0 0 0 100];
%Control Weighing
R = 10; 
Rinv = inv(R);
%Terminal Cost Matrix
S = [1e3 0 0 0; 0 1 0 0; 0 0 1e3 0; 0 0 0 1];

P_0=S;
P = sim("Riccati_P");
P.P.signals.values=flip(P.P.signals.values,3); %backward -> Forward

sim("two_carts.slx");