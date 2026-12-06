% Parámetros físicos 
M = 0.5;    % Masa del carro (kg)
m = 0.2;    % Masa del péndulo (kg)
b = 0.1;    % Fricción del carro
I = 0.006;  % Inercia del péndulo
g = 9.81;   % Gravedad
l = 0.3;    % Longitud al centro de masa del péndulo

% Denominador común
p = I*(M+m)+M*m*l^2; 

% Matrices del sistema linealizado
A = [0      1              0           0;
     0 -(I+m*l^2)*b/p  (m^2*g*l^2)/p   0;
     0      0              0           1;
     0 -(m*l*b)/p       m*g*l*(M+m)/p  0];
B = [     0; 
     (I+m*l^2)/p; 
          0; 
        m*l/p];
C = eye(4);          % Matriz identidad de 4x4: saca los 4 estados completos
D = zeros(4,1);      % Matriz de ceros de 4x1 para acompañar las 4 salidas


