function out = controller(in)

global g M l K
global d xlin ulin soglia P F G R Rinv Q H L 

x1 = in(1);
x2 = in(2);
x3 = in(3);
x4 = in(4);
x3tilde = in(5);
utilde = in(6);
u_c = in(7);

x = [x1;x2;x3;x4];

if(norm(x-xlin)) > soglia*norm(xlin)

%Define operating point
xlin = x;
ulin = u_c;

%Step4: Define system matrices (linearized model)
F=[0 1 0 0; -(g/l)*cos(x(1))-((3*K)/(4*M*l)) 0 ((3*K)/(4*M*l)) 0; 0 0 0 1;((3*K)/(4*M*l)) 0 -(g/l)*cos(x(3))-((3*K)/(4*M*l)) 0];
G=[0; 1/(M*l); 0; 0];
H=[0; 0; 1;0];
d=[x(2); -(g/l)*sin(x(1))-((3*K)/(4*M*l))*(x(1)-x(3)); x(4) ; -(g/l)*sin(x(3))+((3*K)/(4*M*l))*(x(1)-x(3))]; %vettore del sistema non lineare
% L = H*inv(H'*H);

%Step5: Compute P
P = are(F, G*Rinv*G', Q);
end 

%compute b
xtilde = [0; 0; x3tilde; 0];
deltaxtilde = xtilde - xlin; 
deltax = x - xlin;
deltautilde = utilde - ulin;

b = inv((F - G*Rinv*G'*P)')*(-P*d +Q*deltaxtilde - P*G*deltautilde);
out = utilde - Rinv*G'*(P*deltax + b);
e = 28;





