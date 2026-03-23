clear all; close all;
%Parametri simulazione
T=5;
tstep=0.001;

m = 10;
k = 0.5;
%system
F = [0 1 0 0; -k/m 0 k/m 0; 0 0 0 1; k/m 0 -k/m 0];
G = [0 ; 1/m; 0; 0];
H = [0; 0; 1; 0];
%reference-model
A = [-7 -5; 2 0];
B = [4; 0];
C = [2.5; 1.25];

% augmented-system 
n1 = length(F);
n2 = length(A);
Fcap = [F zeros(n1,n2) ; zeros(n2,n1) A];
Gcap =[G; zeros(n2, 1)];
Gamma = [zeros(n1, 1); B];
R=0.000001; 
Rinv = inv(R);
Q= [0 0 0 0;0 0 0 0 ; 0 0 10^16 0 ; 0 0 0 0];
S = diag([0,0,10e5,0]); 
L = H*[inv(H'*H)]; 
Qcap =[Q -Q*L*C'; -C*L'*Q C*L'*Q*L*C'];
Scap =[S -S*L*C'; -C*L'*S C*L'*S*L*C'];

P_0 = Scap;
% P_B0 = S*[x_tildeT];
% 

Riccati = sim("Riccati_Track.slx");

Tracking = sim("b_cap.slx");

b = Tracking.b;
b.signals.values=flip(b.signals.values, 3); %Flip P
Riccati.Pcap.signals.values=flip(Riccati.Pcap.signals.values,3); %Flip P
sim("model_4_12.slx")

