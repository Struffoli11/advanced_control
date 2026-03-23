%Step0: define simulation parameters
T = 50;
tstep = 0.1;
%Step1: define global parameters;
global rho g A1 A2 r f
global d xlin ulin soglia P F G R Rinv Q H L D

f = 1;
A1 = 1;
A2 = 1.5;
g = 9.81;
x = [1, 1]';
u = 0;
soglia = 0.05;
xlin = x;
ulin = u;

%Step2: compute equilibrium points
h2up = 2;
h1up = (sqrt(rho*g*h2up)-r*f)^2/(rho*g);
utildeup=sqrt(rho*g*h1up)/r;
h2down = 1;
h1down = (sqrt(rho*g*h2down)-r*f)^2/(rho*g);
utildedown=sqrt(rho*g*h1down)/r;

%Step3: define control parameters
R = 0.01;
Rinv = inv(R);
Q = diag([0, 10^9]);

%Step4: Define system matrices (linearized model)
F = [ -((rho*g)/(2*A1*r*sqrt(rho*g*x(1)))),  0; ...
       ((rho*g)/(2*A2*r*sqrt(rho*g*x(1)))), -((rho*g)/(2*A2*r*sqrt(rho*g*x(2)))) ];

G=[1/A1; 0];

D = [0;1];

H=[0; 1];

d=[(u/A1 - (sqrt(rho*g*x(1))/(r*A1))); ( (sqrt(rho*g*x(1))/(r*A2)) - (sqrt(rho*g*x(2))/(r*A2)))];

L = H*inv(H'*H);

%Step5: Compute P
P = are(F, G*Rinv*G', Q);

%Step6: Simulate non-linear model
%SimOut = sim("Modello_.slx");