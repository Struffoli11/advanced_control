T=100;
tstep=0.0001;

M = 1;
B = 1;
k = 2;
g = 9.81;

F = [0 1; -k/M -B/M];
G = [0; 1/M];
H = [1;0];
L = H*[inv(H'*H)]; 

disturbo = M*g*sin(deg2rad(30));

D = [0; disturbo];
A = [0 0; 0 0];
C = [1;0];
x1r=10;
x2r=0;
utilde = k*x1r - disturbo;

R=0.01;  
Rinv=inv(R);
Q=diag([10, 10]);
%S=0

P = are(F, G*Rinv*G', Q);

P12 = inv((F - G*Rinv*G'*P)')*(Q*L*C');

b = inv((F - G*Rinv*G'*P)')*(-P*G*utilde - P*D);

 sim("modello_carrellino.slx");