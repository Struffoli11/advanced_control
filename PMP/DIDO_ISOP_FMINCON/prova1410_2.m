clear; clc; close all;

T = 1;
L = 1;
N = 500; % number of time nodes
dt = T/N; % time step size

%gradient methos: iterative way to find max/min of a function

%intial guess for the control; iterative updated 
u0 = 0.1*ones(N,1);
%Hamiltonian formulation
options = optimoptions("fmincon", "Algorithm","sqp", "SpecifyObjectiveGradient",true, ...
     "Display","iter", "MaxIterations",1000);

u_opt = fmincon(@(u)objective_with_grad(u, dt), u0, ...
    [], [], [], [], [], [], @(u)final_constraints(u, dt, L), options);
% 
% %forward integration => trajectories
% %backward integration of co-state var. => optimal control
% 
% %forward integration
[x, y] = forward_dynamics(u_opt, dt); % performs numerical integration of the system

% Plot the optimal trajectory
figure;
plot(x, y);
xlabel('X Position');
ylabel('Y Position');
title('Optimal Trajectory');
grid on;
function [x, y] = forward_dynamics (u, dt)
    N = length(u);
    x = zeros(N+1, 1);
    y = zeros(N+1, 1);
    for i = 1:N
        x(i+1) = x(i) + u(i) * dt; 
        y(i+1) = y(i) + sqrt(1 + u(i)^2) * dt;
    end
end

% Define the objective function and its gradient
function [J, g] = objective_with_grad(u, dt)
    [x, y] = forward_dynamics(u, dt);
    
    %we negate J to perform maximization
    J = -sum(x)*dt; %fmincon minimizes function; since we want to maximize J we invert the sign of the functional cost
    
    N = length(u);
    
    %define co-state variables
    lambda_x = zeros(N+1, 1);
    lambda_y = zeros(N+1, 1);
    lambda_x(end) = 0;
    lambda_y(end) = 0;
    %backward integration
    for i = N:-1:1
       lambda_x(i) = lambda_x(i+1) + dt;
       lambda_y(i) = lambda_y(i+1);
    end

    g = zeros(N, 1); % Initialize gradient vector
    for k = 1:N
      g(k) = -(lambda_x(k+1)*dt + lambda_y(k+1)*(u(k)*dt/sqrt(1+u(k)^2)));
    end
end

% Define the constraints for the optimization problem
    function [c, ceq] = final_constraints(u, dt, L)
            [x, y] = forward_dynamics(u, dt);
        c = []; % No inequality constraints
        %ceq = zero vector
        ceq = [x(end) - 0; y(end) - L]; % Equality constraint: final position must equal L
    end