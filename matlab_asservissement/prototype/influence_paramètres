% --- PARAMÈTRES FIXES DE BASE ---
g = 9.81;
m1 = 0.295;       % Masse cadre (kg)
J1 = 0.0042;      % Inertie cadre (kg.m^2)
l1 = 0.11010;     % Hauteur CdM cadre (m)
c1 = 0.05;        % Frottement visqueux cadre (Nm.s/rad)
c2 = 0.00005;     % Frottement visqueux roue (Nm.s/rad)

% --- PARAMÈTRES MOTEUR (Pololu 37D 19:1) ---
Vm = 12;                       % Tension [V]
Ra = 12/5.5;                   % Résistance [ohm]
Kt = 8.5*0.0980665/5.5;        % Constante de couple [N.m/A]
Kb = 12/(530*2*pi/60);         % Constante de FCEM [V.s/rad]

% --- CRÉATION DE LA FIGURE ---
figure('Name', 'Influence des paramètres', 'Color', 'w', 'Position', [100 100 800 950]);

styles = {'k-', 'k--', 'k:'};

%% =========================================================
% (a) INFLUENCE DE l2
% =========================================================
l2_values = [0.05, 0.1255, 0.2];
labels_a = {'l_2 = 0.05 m', 'l_2 = 0.1255 m', 'l_2 = 0.2 m'};

subplot(3,2,1); hold on;
subplot(3,2,2); hold on;

for i = 1:length(l2_values)
    l2 = l2_values(i);
    [t, theta, dphi] = simuler_systeme(m1, l1, J1, 0.2954, l2, 0.002169, c1, c2, Kt, Kb, Ra, Vm, g);
    
    Torque_motor = Kt * (Vm - Kb*dphi) / Ra;
    Torque_weight = abs( (m1*l1 + 0.2954*l2) * g * sin(theta) );
    
    subplot(3,2,1); plot(t, Torque_motor, styles{i}, 'LineWidth', 1.4);
    subplot(3,2,2); plot(t, Torque_weight, styles{i}, 'LineWidth', 1.4);
end
subplot(3,2,1); title('Couple généré par le moteur'); xlabel('Temps (s)'); ylabel('Couple (Nm)'); grid on; legend(labels_a, 'Location', 'northeast');
subplot(3,2,2); title('Couple dû au poids du système'); xlabel('Temps (s)'); ylabel('Couple (Nm)'); grid on; legend(labels_a, 'Location', 'northeast');

%% =========================================================
% (b) INFLUENCE DE m2
% =========================================================
m2_values = [0.15, 0.2954, 0.45];
labels_b = {'m_2 = 0.15 kg', 'm_2 = 0.2954 kg', 'm_2 = 0.45 kg'};

subplot(3,2,3); hold on;
subplot(3,2,4); hold on;

for i = 1:length(m2_values)
    m2 = m2_values(i);
    [t, theta, dphi] = simuler_systeme(m1, l1, J1, m2, 0.1255, 0.002169, c1, c2, Kt, Kb, Ra, Vm, g);
    
    Torque_motor = Kt * (Vm - Kb*dphi) / Ra;
    Torque_weight = abs( (m1*l1 + m2*0.1255) * g * sin(theta) );
    
    subplot(3,2,3); plot(t, Torque_motor, styles{i}, 'LineWidth', 1.4);
    subplot(3,2,4); plot(t, Torque_weight, styles{i}, 'LineWidth', 1.4);
end
subplot(3,2,3); xlabel('Temps (s)'); ylabel('Couple (Nm)'); grid on; legend(labels_b, 'Location', 'northeast');
subplot(3,2,4); xlabel('Temps (s)'); ylabel('Couple (Nm)'); grid on; legend(labels_b, 'Location', 'northeast');

%% =========================================================
% (c) INFLUENCE DE J2
% =========================================================
J2_values = [0.001, 0.002169, 0.0045];
labels_c = {'J_2 = 0.001 kg.m^2', 'J_2 = 0.002169 kg.m^2', 'J_2 = 0.0045 kg.m^2'};

subplot(3,2,5); hold on;
subplot(3,2,6); hold on;

for i = 1:length(J2_values)
    J2 = J2_values(i);
    [t, theta, dphi] = simuler_systeme(m1, l1, J1, 0.2954, 0.1255, J2, c1, c2, Kt, Kb, Ra, Vm, g);
    
    Torque_motor = Kt * (Vm - Kb*dphi) / Ra;
    Torque_weight = abs( (m1*l1 + 0.2954*0.1255) * g * sin(theta) );
    
    subplot(3,2,5); plot(t, Torque_motor, styles{i}, 'LineWidth', 1.4);
    subplot(3,2,6); plot(t, Torque_weight, styles{i}, 'LineWidth', 1.4);
end
subplot(3,2,5); xlabel('Temps (s)'); ylabel('Couple (Nm)'); grid on; legend(labels_c, 'Location', 'northeast');
subplot(3,2,6); xlabel('Temps (s)'); ylabel('Couple (Nm)'); grid on; legend(labels_c, 'Location', 'northeast');

%% =========================================================
% FONCTION DE SIMULATION
% =========================================================
function [t, theta, dphi] = simuler_systeme(m1, l1, J1, m2, l2, J2, c1, c2, Kt, Kb, Ra, Vm, g)
    M11 = m1*l1^2 + m2*l2^2 + J1 + J2;
    Det = M11*J2 - J2^2;
    
    ode_fun = @(t, x) [x(2);
        (J2 * ((m1*l1 + m2*l2)*g*sin(x(1)) - c1*x(2)) - J2 * (Kt*(Vm - Kb*x(4))/Ra - c2*x(4))) / Det;
        x(4);
        (-J2 * ((m1*l1 + m2*l2)*g*sin(x(1)) - c1*x(2)) + M11 * (Kt*(Vm - Kb*x(4))/Ra - c2*x(4))) / Det;
        ];
    
    options = odeset('RelTol', 1e-5, 'AbsTol', 1e-5);
    [t, x] = ode45(ode_fun, [0 2], [0, 0, 0, 0], options);
    
    theta = x(:,1);
    dphi = x(:,4);
end
