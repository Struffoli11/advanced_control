clear all
clc
close all

%% Parametri
T = 50;
tstep = 0.01;

A1=1;
A2=1.5;
r=1;
rho=1;
g=9.8;
d=1;

%punto di equilibrio
x2r=2;
x1r=(sqrt(rho*g*x2r)-r*d)^2/(rho*g);
u_eq=sqrt(rho*g*x1r)/r
x_eq=[x1r; x2r];

F =[-(rho*g)/(2*A1*r*sqrt(rho*g*x1r)) 0; 
    (rho*g)/(2*A2*r*sqrt(rho*g*x2r)) -(rho*g)/(2*A2*r*sqrt(rho*g*x2r))]
G=[1/A1; 0]

Q = diag([1,10000]); %visto che voglio h2=2, avrà impatto maggiore q2
R = 0.01; %devo tenere R piccolo
Rinv = inv(R);



%% Equazione di Riccati e guadagno ottimo
P = are(F, G*Rinv*G', Q);
K = -Rinv * G' * P;
Acl = F + G*K;
eig_Acl = eig(Acl);

disp('Matrice P = '); disp(P);
disp('Guadagno ottimo K = '); disp(K);
disp('Autovalori sistema chiuso = '); disp(eig_Acl.');