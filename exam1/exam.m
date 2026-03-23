%simulation parameters
T = 100;
tstep = 0.01;
%coefficients
M = 50;
B = 0.2;
K = 5;
g = 9.81;
%system matrices
F = [0 1; -K/M -B/M];
G = [0; g];
H = [1 0]';
L = H*[inv(H'*H)];
%contol matrices
R = 0.01;
Rinv = inv(R);
Q = diag([1e4, 1]);
%steady state control
%utilde = 10*K/(M*g);
%Algebraic Riccati Equation
P = are(F, G*Rinv*G', Q);
% b = inv((F - G*Rinv*G'*P)')*[-P*G*utilde + Q*xtilde] (xtilde ->
% signal_editor
SimOut = sim("modello_esame.slx");
%Post Simulation Graphs
x = SimOut.x;
u = SimOut.u;
ref = SimOut.ref;

figure
plot(x.time, x.signals.values);
xlabel('Time (s)');
ylabel('Position of the cart (meters)');
hold on;
plot(ref.time, ref.signals.values);
legend('Cart Position', 'Reference Signal');
grid on;


