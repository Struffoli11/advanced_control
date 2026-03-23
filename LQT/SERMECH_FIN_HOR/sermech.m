clear all; close all;
%Parametri simulazione
T=10;
tstep=0.0001;
%Modello parametri
m=1;
b=0.1;
k=10;
%Sistema
F = [0 1; -k/m -b/m];
G = [0; 1/m];
H =[1 0]';
%Condizioni iniziali sistema (pos = 0, vel = 0)
x_pos = 0;
x_vel = 0;
%Servomeccanismo
A = [0 1; 0 0];
C = [1 0]';
%Condizioni iniziali sistema (pos = 0, vel = 0)
z_pos = 0;
z_vel = 1;

%Anello chiuso le performance dipendono scelta Q e R
% Q>>R Regolazione veloce,controllo aggressivo 10000 0.001
% Q<<R Regolazione lenta, controllo tranquillo 
R=0.0001;  
Rinv=inv(R);
Q=diag([1e3,1]);
S = diag([1e3,1]); %Piu grande meglio e
L = H*[inv(H'*H)]; 

n1 = length(F);
n2 = length(A);
Fcap = [F zeros(n1,n2) ; zeros(n2,n1) A];
Gcap =[G; zeros(n2, 1)];
Qcap =[Q -Q*L*C'; -C*L'*Q C*L'*Q*L*C'];
Scap =[S -S*L*C'; -C*L'*S C*L'*S*L*C'];

Pcap0 = Scap;
%S = zeros(4,4);
SimOut = sim("Riccati_Track");
SimOut.Pcap.signals.values=flip(SimOut.Pcap.signals.values,3); %Flip P
Pcap = SimOut.Pcap
SimOut1 = sim("model.slx");
plot(SimOut1.x1.time, SimOut1.x1.Data) 
hold on 
plot(SimOut1.Ref.time, SimOut1.Ref.Data) 
legend("ServoMeccanismo","Riferimento")