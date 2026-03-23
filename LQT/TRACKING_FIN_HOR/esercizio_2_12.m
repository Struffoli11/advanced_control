%Parametri simulazione
T=10;
tstep=0.0001;

m = 2;
k = 500;

F = [0 1 0 0; -k/m 0 k/m 0; 0 0 0 1; k/m 0 -k/m 0];
G = [0 ; 1/m; 0; 0];
H = [0; 0; 1; 0];
% c=1;
% for i = 0:tstep:10
%     if(i<=5)
%         y_tilde(c) = i;
%     else 
%         y_tilde(c) = 5;
%     end
%     c = c+1;
% end

%Condizioni iniziali sistema (pos = 0, vel = 0)
% x_10 = 0;
% x_20 = 0;
% x_30 = 0;
% x_40 = 0;

R=0.001;  
Rinv=inv(R);
Q=diag([1, 1, 1e8, 1e3]);
S = diag([1, 1, 1e8,1e3]); %Piu grande meglio e
L = H*[inv(H'*H)]; 

x_tildeT = [0;0;5;0];
P_0 = S;
P_B0 = -S*[x_tildeT];

Riccati = sim("Riccati_P.slx");
Reference = sim("signals.slx");

Reference.y_tilde.signals.values=flip(Reference.y_tilde.signals.values,1); %Flip y_tilde

Tracking = sim("b.slx");

Tracking.b.signals.values=flip(Tracking.b.signals.values); %Flip b

Riccati.P.signals.values=flip(Riccati.P.signals.values, 3); %Flip P

sim("tracking.slx")
% x_tilde.signals.values = y_tilde;
% x_tilde.signals.dimensions = [1, 1];
% x_tilde.signals.label = "";
% x_tilde.time = 0:tstep:10;