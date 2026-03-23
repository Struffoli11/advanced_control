T=100;
tstep=0.0001;

M = 2;
B = 0.5;

F = [0 1; 0 -B/M];
G = [0; 1/M];
H = [1; 0];

R=4;  
Rinv=inv(R);
Q=diag([1, 0]);

%S=0
L = H*[inv(H'*H)]; 
x_tildeT = [0; 10];

P = are(F, G*Rinv*G', Q);
%u_tilde = 0
x_tilde = [10;0];

K = G*Rinv*G'*P;
b = inv((F-K)')*Q*x_tilde;

sim("model_9_12.slx");