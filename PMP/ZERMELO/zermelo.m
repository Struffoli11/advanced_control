%% Zermelo's Problem 

global A
global B
global C
global L
global V

A=0.1;
B=0.1;
C=0.1;
L = 1;
V = 0.5;

par=lsqnonlin(@fun,[A,B,C]);