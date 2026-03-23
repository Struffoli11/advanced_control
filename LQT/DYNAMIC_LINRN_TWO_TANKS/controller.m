function out = controller(in)

global rho g A1 A2 r
global f xlin ulin soglia P F G R Rinv Q H L d d_r

x1 = in(1);
x2 = in(2);
x2tilde = in(3);
utilde = in(4);
u_c = in(5);

x = [x1;x2];

if(norm(x-xlin)) > soglia*norm(xlin)

%Define operating point
xlin = x;
ulin = u_c;

%Step4: Define system matrices (linearized model)
F = [ -((rho*g)/(2*A1*r*sqrt(rho*g*x(1)))),  0; ...
       ((rho*g)/(2*A2*r*sqrt(rho*g*x(1)))), -((rho*g)/(2*A2*r*sqrt(rho*g*x(2)))) ];

G=[1/A1; 0];

H=[0; 1];

d_r = [(u_c/A1-(sqrt(rho*g*x(1))/(r*A1))); 
    ((sqrt(rho*g*x(1))/(r*A2))-(sqrt(rho*g*x(2))/(r*A2)))+d/A2];

%temp = (sqrt(rho*g*x(1))/(r*A1));

L = H*inv(H'*H);

%Step5: Compute P
P = are(F, G*Rinv*G', Q);
end 

%compute b

deltautilde = utilde - ulin;
deltax = x - xlin;
deltaxtilde = [0; x2tilde] - xlin; 

b = inv((F - G*Rinv*G'*P)')*(-P*d_r + Q*deltaxtilde - P*G*deltautilde);

out = utilde - Rinv*G'*(P*deltax + b);






