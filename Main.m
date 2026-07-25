clear all; close all; clc
%% Universidade Federal de Uberlândia 
% Projeto de Conclusão do Curso de Engenharia Aeronáutica
% Título: Controle e guiamento de sistemas autonomos de entrega precisa por paraquedas 
% Autora: Isabela Ferreira Teixeira 
% Orientador: Pedro Augusto Queiroz de Assis 
% Ano: 2026
%% Parâmetros do PADS (Fonte: Guidance & Control of a Parafoil-Based Landing on Titan)
 
rho = 1.2;                                                                 % Densidade do ar [kg/m^3]  
g = 9.81;

AR = 3.0;                                                                   % Razão de aspecto
S  = 3.14;                                                                  % Área do Canopy [m^2]
b  = sqrt(S*AR);                                                            % Envergadura do Canopy[m]
c = sqrt(S/AR);                                                             % Corda do Canopy [m]
t = 0.075;                                                                  % Espessura do Canopy [m]
a = 0.164;                                                                  % Altura do Canopy [m]
mp = 0.002;                                                                 % Massa do Canopy [kg]
me = 0.09*rho*b*c^2;                                                        % Massa de ar aprisionada no canopy [kg]
R = 1.84;                                                                   % Comprimento das linhas [m]
rigg_ang_deg = -12;                                                         % Rigging Angle [deg]
rigg_ang = rigg_ang_deg * pi/180;                                           % Rigging Angle [rad]
episilon = 47.74*pi/180;                                                    % Anhedral angle [rad]
ds_max = 0.16;

% Propriedades da carga útil
al = 0.5;                                                                   % Profundidade [m]
bl = 0.5;                                                                   % Largura[m]
cl = 0.5;                                                                   % Altura [m]
ml = 200;                                                                   % Massa [kg]
Sl = 0.25;                                                                  % Drag Surface [m^2]

m = mp + ml;

%% Inércias 

% Momentos de inércia da carga em relação aos eixos do corpo

Ixl = (ml/12)*(bl^2+cl^2); 
Iyl = (ml/12)*(al^2+cl^2); 
Izl = (ml/12)*(al^2+bl^2); 


% Momento de inércia do paraquedas 

v_vol = 0.09*c^2*b; 
h_mean = v_vol/(c*b); 

Ixp = ((v_vol*rho+mp)/12)*(b^2+h_mean^2); 
Iyp = ((v_vol*rho+mp)/12)*(c^2+h_mean^2); 
Izp = ((v_vol*rho+mp)/12)*(c^2+b^2); 

% Projetando esses momentos de inércia para o eixo do corpo

Ixx = Ixp*cos(rigg_ang)^2+Izp*sin(rigg_ang)^2;                              % Momento de Inércia em relação ao eixo xb[kg*m^2]
Iyy = Iyp;                                                                  % Momento de Inércia em relação ao eixo yb [kg*m^2]
Izz = Ixp*sin(rigg_ang)^2+Izp*cos(rigg_ang)^2;                              % Momento de Inércia em relação ao eixo zb [kg*m^2]
Ixz = 0.5*(Izp-Ixp)*sin(2*rigg_ang);                                        % Produto de Inércia [kg*m^2]

I = [Ixx 0 Ixz; 0 Iyy 0; Ixz 0 Izz];        


A = 0.666*rho*(1+(8/3)*(a/b)^2)*t^2*b;
B = 0.267*rho*(1 + 2*((a/b)^2)/(((t/c)^2)*AR^2*(1 - (t/c)^2)))*t^2*c;
C = 0.785*rho*sqrt(1+2*(a/b)^2*(1-(t/c)^2))*(AR/(1+AR))*c^2*b;

IA = 0.055*rho*(AR/(1+AR))*c^2*b^3; 
IB = 0.0308*rho*(AR/(1+AR))*(1+(pi/6)*(1+AR)*AR*(a/b)^2*(t/c)^2)*c^4*b;
IC = 0.0555*rho*(1+8*(a/b)^2)*t^2*b^3; 


Iam = diag([A,B,C]);                                                        % Matriz de massa aparente [kg]
Iai = diag([IA, IB, IC]);                                                   % Matriz de inertia aparente[kg*m^2]


rBM = [0 ;0; -R*cos(episilon)];                                             % Vetor do centro de massa ao centro de massa aparente [m]

%% Coeficientes Aerodinâmicos
Clp   = -0.84;                                                              % Coeficiente de amortecimento de rolagem devido à taxa de rolagem
Clr= -0.082;                                                                % Coeficiente de amortecimento de rolagem devido à taxa de guinada
Clphi = -0.01;                                                              % Coeficiente de rolamento para eliminar o deslocamento do centro de pressão        
Cl_da  = -0.0035;                                                           % Coeficiente de momento de rolagem devido à deflexão assimétrica das cordas
Clbeta = -0.036;                                                            % Coeficiente de momento de rolamento devido ao ângulo de derrapagem

CL_ds = 0.21;                                                               % Coeficiente de sustentação devido à deflexão simétrica dos freios (valor não fornecido pelo livro)
CL0 = 0.091;                                                                % Coeficiente de sustentação para ângulo de ataque nulo 
CLalpha = 0.90;                                                             % Inclinação da curva de sustentação em função do ângulo de ataque 

Cnr   = -0.27;                                                              % Coeficiente de momento de guinada devido à taxa de guinada
Cn_da  =  0.0155;                                                           % % Coeficiente de momento de guinada devido à deflexão assimétrica das cordas
Cn_beta = -0.0015;                                                          % Coeficiente de momento de guinada devido ao ângulo de derrapagem
Cnp = -0.082;                                                               % Coeficiente de momento de guinada devido à taxa de rolagem

Cd0   = 0.25;                                                               % Coeficiente de arrasto para sustentação nula
Cd_alpha2 = 0.12;                                                           
Cd_ds = 0.30;                                                               % Coeficiente de arrasto devido à deflexão simétrica das cordas (valor não fornecido pelo livro)


Cybeta = -0.23;                                                             % Coeficiente de força lateral devido ao ângulo de derrapagem

 
Cm0 =0.35;                                                                  % Coeficiente de momento de arfagem para sustentação nula
Cm_alpha = -0.72;                                                           % Coeficiente de momento de arfagem devido ao ângulo de ataque  
Cmq = -1.49;                                                                % Coeficiente de amortecimento em arfagem devido à taxa de arfagem


%% Linearização

% Ponto de operação: free gliding
u0 = 12; 
v0 = 0; 
w0 = 6; 
p0 = 0; 
q0 = 0;
r0 = 0; 
phi0 = 0; 
theta0 = -3*pi/180; 
psi0 = 0; 

da0 = 0; 
ds0 = 0;

mdl = 'Modelo_dinamico';  
open_system(mdl)

LIN = linearize(mdl); 

%% Projeto do controlador LQR 

%Matriz de perfomance dos estados
Q = [10 0 0 0 0 0 0 0 0; 
     0 10 0 0 0 0 0 0 0;
     0 0 1 0 0 0 0 0 0;
     0 0 0 1 0 0 0 0 0;
     0 0 0 0 1 0 0 0 0;
     0 0 0 0 0 10 0 0 0;
     0 0 0 0 0 0 1 0 0;
     0 0 0 0 0 0 0 1 0;
     0 0 0 0 0 0 0 0 800];

% Matriz esforço de controle
R = [40000 0;0 100];

% Matriz de ganho ótimo
K =  lqr(LIN.A, LIN.B, Q, R);

clp = 'Closed_Loop';  
open_system(clp)
%% Ponto de impacto e cálculo do erro
y_d = -800; 
x_d = 1000;
X = out.pos3d.signals.values(:,1); 
Y = out.pos3d.signals.values(:,2); 
Z = out.pos3d.signals.values(:,3);

idx = find(Z(1:end-1) < 0 & Z(2:end) >= 0); % Encontra o ponto em que o PADS atinge o solo

X_impacto = X(idx);
Y_impacto = Y(idx);
Z_impacto = Z(idx);

altitude = -Z;
erro = sqrt((x_d-X_impacto)^2+(y_d-Y_impacto)^2);

%% Plot Trajetória 3D 

figure; 
plot3(Y(1:idx), X(1:idx), altitude(1:idx), 'LineWidth', 1.8);
grid on; box on;

hold on;

IPI = plot3(y_d, x_d, 0, ...
    'rx', ...
    'MarkerSize', 10, ...
    'LineWidth', 1.5, ...
    'DisplayName', 'Alvo');
xlabel('Leste [m]'); ylabel('Norte [m]'); zlabel('Altitude [m]');
title('Trajetória 3D');
zlim([0 max(altitude)]);
legend(IPI,'Alvo','Location','best')

% Export da imagem em boa qualidade
exportgraphics(gca,'3D_5simu.png','Resolution',600)
%% Plot Trajetória 2D 

figure;
plot(Y(1:idx), X(1:idx),'LineWidth', 1.8);
grid on; box on;
hold on;

IPI = plot3(y_d, x_d, 0, ...
    'rx', ...
    'MarkerSize', 10, ...
    'LineWidth', 1.5, ...
    'DisplayName', 'Alvo');

xlabel('Leste [m]'); ylabel('Norte [m]');
title('Trajetória 2D');
legend(IPI,'Alvo','Location','best')


% Export da imagem em boa qualidade
exportgraphics(gca,'2D_5simu.png','Resolution',600)

%% Plot Evolução Temporal dos Estados

t = out.estados.time;
x = out.estados.signals.values;

figure('Position',[100 100 900 800]);

% Velocidades lineares
subplot(3,1,1)
plot(t,x(:,1),'LineWidth',1.5); hold on;
plot(t,x(:,2),'LineWidth',1.5);
plot(t,x(:,3),'LineWidth',1.5);
grid on;
ylabel('Velocidade [m/s]');
legend('$u$','$v$','$w$', ...
    'Interpreter','latex','Location','best');

% Velocidades angulares
subplot(3,1,2)
plot(t,rad2deg(x(:,4)),'LineWidth',1.5); hold on;
plot(t,rad2deg(x(:,5)),'LineWidth',1.5);
plot(t,rad2deg(x(:,6)),'LineWidth',1.5);
grid on;
ylabel('Velocidade angular [°/s]');
legend('$p$','$q$','$r$', ...
    'Interpreter','latex','Location','best');

%Ângulos de Euler
subplot(3,1,3)
plot(t,rad2deg(wrapToPi(x(:,7))),'LineWidth',1.5); hold on;
plot(t,rad2deg(wrapToPi(x(:,8))),'LineWidth',1.5);
plot(t,rad2deg(wrapToPi(x(:,9))),'LineWidth',1.5);
grid on;
xlabel('Tempo [s]');
ylabel('Atitude [°]');
legend('$\phi$','$\theta$','$\psi$', ...
    'Interpreter','latex','Location','best');


% Export da imagem em boa qualidade
exportgraphics(gcf,'estados.png','Resolution',600);
%% Plot da entrada de comando 
% Exporta a imagem do scope do comando (No scope selecionar 'Print to figure' e depois rodar essa seção))

xlabel(gca,'Tempo [s]');
ylabel(gca,'Magnitude do comando [m]');
exportgraphics(gca,'u_5simu.png','Resolution',600)
