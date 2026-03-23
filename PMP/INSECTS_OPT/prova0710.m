clear; clc; close all;

syms w(t) q(t) lambda_w(t) lambda_q(t) u b c mu T;

Dw = b*u*w - mu*w; %b => grow population rate
Dq = c*(1-u)*w;

%cost function
J = q(T);

H = lambda_w*(b*u*w - mu*w) + lambda_q*c*(1-u)*w;

Dlambda_w = -diff(H, w);
Dlambda_q = -diff(H, q);

lambda_w_T = lambda_w(T) == 0;
lambda_q_T = lambda_q(T) == 1;

%constant 
lambda_q(t) = 1;

%initial conditions
w0 = 1;
q0 = 0;

dH_du = diff(H, u);

% 0 <= u <= 1
u_opt = piecewise(dH_du > 0, 1, dH_du<0, 0);

%adjoint equations are integrated backwards in time
lambda_w_dot0 = diff(lambda_w, t) == mu*lambda_w - c; %u(T) = 0
cond = lambda_w_T
%solve symbolic differential equations
lambda_w_sol = dsolve(lambda_w_dot0, cond);
disp('Lambda_w(t) for t < T (u=0)')
disp(lambda_w_sol)

syms tstar
lambda_w_star = (c/mu)*(1 -exp(mu*(tstar-T)));
eq = b*lambda_w_star-c==0
lambda_w_star = c/b
t_star_sol = solve(eq, tstar)
disp('Switching time t* :')
disp(t_star_sol)
disp('Lambda_w(t) for t*:')
disp(lambda_w_star)

syms lambda_w1(t)
lambda_w_dot1 = diff(lambda_w1, t) == -(b-mu)*lambda_w1
cond = lambda_w1(tstar)==subs(lambda_w_sol, t, t_star_sol)
lambda_w_sol1 = dsolve(lambda_w_dot1, cond)
disp('Lambda_w(t) for t < t*:')
disp(lambda_w_sol1)


syms t t_star_val
lambda_w_fun(t) = piecewise(t < t_star_val, lambda_w_sol1, ...
    t >= t_star_val, lambda_w_sol)

b_val = 0.8, mu_val = 0.5; c_val = 0.5; T_val = 10;

dt = 0.01;
tvec = 0:dt:T_val;
N = length(tvec)
lambda_w_vec = zeros (1, N);
%compute numerical switching time
t_star_num = double(subs(t_star_sol, [b, c, mu, T], [b_val, c_val, mu_val, T_val]));
%lambda_w_sol0_num  = subs(lambda_w_sol)
% lambda_w_sol0_num= subs(lambda_w_sol, [b,c,mu,T], [b_val,c_val,mu_val,T_val]); %"subs" subsitutes the numerical values into the function
% 
% u_vec = zeros(1,N)
% 
% 
% 
% u_vec = timeseries(u_vec, 0:dt:(length(u_vec)-1)*dt);
% Substitute numerical constants into the symbolic solutions
lambdaw_sol0_num = subs(lambda_w_sol, [b, c, mu, T], [b_val, c_val, mu_val, T_val]);
lambdaw_sol1_num = subs(lambda_w_sol1, [b, c, mu, T, tstar, t_star_sol], ...
                        [b_val, c_val, mu_val, T_val, t_star_num, t_star_num]);

for i = 1:N
    if tvec(i) < t_star_num
        lambdaw_vec(i) = double(subs(lambdaw_sol1_num, t, tvec(i)));
    else
        lambdaw_vec(i) = double(subs(lambdaw_sol0_num, t, tvec(i)));
    end
end

%% --- Compute optimal control u(t) ---
u_vec = zeros(1, N);
for i = 1:N
    if tvec(i) < t_star_num
        u_vec(i) = 1; % before switch
    else
        u_vec(i) = 0; % after switch
    end
end

%% --- Plot results ---
figure;
subplot(2,1,1);
plot(tvec, lambdaw_vec, 'LineWidth', 1.8);
xlabel('Time t'); ylabel('\lambda_w(t)');
title('Costate function \lambda_w(t)');
grid on;
xline(t_star_num, '--r', 't^*');

subplot(2,1,2);
stairs(tvec, u_vec, 'LineWidth', 1.8);
xlabel('Time t'); ylabel('u(t)');
title('Optimal control u(t)');
ylim([-0.2 1.2]);
grid on;
xline(t_star_num, '--r', 't^*');

disp('Simulation complete.');

