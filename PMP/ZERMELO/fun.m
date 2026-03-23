function err=fun(x)
global A
global B
global C

xf=200;
yf=10;
SimOut = sim('Zermelo_2025.slx');
uyend=5*exp(-SimOut.Y(end)-5)^2/5;
theta=acos(max(min(10/(-1/A-uyend),1),-1));
err=10*(SimOut.X(end)-xf)^2+200*(SimOut.Y(end)-yf)^2+(SimOut.teta(end)-theta)^2;
return
