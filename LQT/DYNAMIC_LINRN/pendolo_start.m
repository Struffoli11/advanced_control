%Step0: define simulation parameters
T = 50;
tstep = 0.1;
%Step1: define global parameters;
global g M l K
global d xlin ulin soglia P F G R Rinv Q H L 
M=1;
K=10;
l=0.1;
g=9.8;
x = [0, 0, 0, 0]';
u = 0;
soglia = 0.05;
xlin = x;
ulin = u;

%Step2: compute equilibrium points
th2up = pi/4;
th1up = th2up +(4*M*g*sin(th2up))/(3*K);
utildeup= M*g*sin(th1up)+(3/4)*K*th1up-(3/4)*K*th2up;
th2down = -pi/4;
th1down = th2down +(4*M*g*sin(th2down))/(3*K);
utildedown= M*g*sin(th1down)+(3/4)*K*th1down-(3/4)*K*th2down;

%Step3: define control parameters
R = 0.01;
Rinv = inv(R);
Q = diag([0, 0, 10^9, 0]);

%Step4: Define system matrices (linearized model)
F=[0 1 0 0; -(g/l)*cos(x(1))-((3*K)/(4*M*l)) 0 ((3*K)/(4*M*l)) 0; 0 0 0 1;((3*K)/(4*M*l)) 0 -(g/l)*cos(x(3))-((3*K)/(4*M*l)) 0];
G=[0; 1/(M*l); 0; 0];
H=[0; 0; 1;0];
d=[x(2); -(g/l)*sin(x(1))-((3*K)/(4*M*l))*(x(1)-x(3)); x(4) ; -(g/l)*sin(x(3))+((3*K)/(4*M*l))*(x(1)-x(3))]; %vettore del sistema non lineare
L = H*inv(H'*H);

%Step5: Compute P
P = are(F, G*Rinv*G', Q);

%Step6: Simulate non-linear model
SimOut = sim("Modello_.slx");