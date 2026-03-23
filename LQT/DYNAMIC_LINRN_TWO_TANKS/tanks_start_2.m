%Step0: define simulation parameters
T = 30;
tstep = 0.01;

%Step1: define global parameters;
global rho g A1 A2 r 
global xlin ulin soglia P F G R Rinv Q H L d d_r

d = 1;
A1 = 1;
A2 = 1.5;
g = 9.81;
rho = 1;
r = 1;

%Step2: compute equilibrium point
h2up = 2;
h1up = (sqrt(rho*g*h2up)-r*d)^2/(rho*g);
utildeup= sqrt(rho*g*h1up)/r;

h2down = 1;
h1down = (sqrt(rho*g*h2down)-r*d)^2/(rho*g);
utildedown = sqrt(rho*g*h1down)/r;

%Step3: define control parameters
R=0.84;
Rinv=inv(R);
Q=diag([0 30]);

%Initial State
x = [1, 1]';
u = 0;

soglia = 0.05;
xlin = x;
ulin = u;

%Step4: Define system matrices (linearized model)
F = [ -((rho*g)/(2*A1*r*sqrt(rho*g*x(1)))),  0; ...
       ((rho*g)/(2*A2*r*sqrt(rho*g*x(1)))), -((rho*g)/(2*A2*r*sqrt(rho*g*x(2)))) ];

G = [1/A1; 0];

H = [0; 1];

d_r = [((u/A1)-(sqrt(rho*g*x(1))/(r*A1))); 
    ((sqrt(rho*g*x(1))/(r*A2))-(sqrt(rho*g*x(2))/(r*A2)))+d/A2];

L = H*inv(H'*H);

%Step5: Compute P
P = are(F, G*Rinv*G', Q);

%Step6: Simulate non-linear model
SimOut = sim("Modello_old.slx");

figure
p1 = plot(SimOut.ref.time, SimOut.ref.signals.values);
hold on;
p2 = plot(SimOut.h2.time, SimOut.h2.signals.values);
p = [p1; p2];
legend(p, "reference", "tank 2 height");

% 3. format the strings
% Use %.2g to automatically switch between standard and scientific notation
% str_R    = sprintf('R = %g', R);
% 
% Use mat2str for Q. The '3' argument asks for 3 digits of precision.
% This handles the mix of 1e-10 and 30 automatically.
% str_Q    = ['Q = ' mat2str(Q, 3)]; 
% 
% 4. Combine into a list (Cell Array)
% The empty string ' ' creates a visual gap between R and Q
% textbox_content = {str_R, ' ', str_Q};
% 
% 5. Create the Text Box
% 'Interpreter', 'tex' allows you to use subscripts or superscripts like R^{-1}
% annotation('textbox', [0.65, 0.4, 0.1, 0.1], ...
%            'String', textbox_content, ...
%            'FitBoxToText', 'on', ...
%            'BackgroundColor', 'white', ...
%            'FaceAlpha', 0.8, ... % Slightly transparent background
%            'Interpreter', 'tex');