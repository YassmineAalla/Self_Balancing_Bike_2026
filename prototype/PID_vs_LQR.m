clear; clc; close all;

%% =========================================================================
%  PARAMETRES PHYSIQUES (identiques à ton prototype)
%% =========================================================================
g  = 9.81;
m1 = 0.29554;       % Masse pendule (kg)
m2 = 0.29539;       % Masse roue (kg)
l1 = 0.1101;        % Bras pendule (m)
l2 = 0.1255;        % Bras roue (m)
J1 = 4.6126e-4;     % Inertie pendule (kg.m^2)
J2 = 2.1693e-3;     % Inertie roue (kg.m^2)
c1 = 0.0;          % Frottement pivot
c2 = 0.0000;       % Frottement roue

Vbus = 12.0;  Ra = 2.182;  Kt = 0.1516;  Kb = 0.2339;  Imax = 5.0;

% --- Gains ---
Kp = 55.0;  Ki = 180.0;  Kd = 3.2;          % Boucle interne
Kpw = 0.0065;  Kiw = 0.0025;                % Boucle externe

% --- Simulation ---
dt = 0.005;  T_sim = 8.0;  N = round(T_sim/dt);
t = (0:N-1)'*dt;

M11 = m1*l1^2 + m2*l2^2 + J1 + J2;
M   = [M11, J2; J2, J2];
Mg  = (m1*l1 + m2*l2)*g;

theta0 = deg2rad(5);          % Condition initiale : 5 deg

%% =========================================================================
%  PERTURBATION EXTERNE (au milieu de la simulation)
%% =========================================================================
t_pert_debut = 4.0;         % Instant de début de la perturbation (s)
t_pert_fin   = 4.2;         % Instant de fin (s)
Tau_perturb  = 0.15;        % Amplitude du couple perturbateur (N.m)

% Créneau de perturbation : 0 avant 4 s, Tau_perturb entre 4 et 4.2 s, 0 après
tau_d = zeros(N,1);
tau_d(t >= t_pert_debut & t <= t_pert_fin) = Tau_perturb;

%% =========================================================================
%  LANCEMENT DES 2 SIMULATIONS
%% =========================================================================
R_sans    = simuler(false, theta0, dt, T_sim, M, Mg, c1, c2, ...
                     Kp, Ki, Kd, Kpw, Kiw, Vbus, Ra, Kt, Kb, Imax, tau_d);
R_cascade = simuler(true,  theta0, dt, T_sim, M, Mg, c1, c2, ...
                     Kp, Ki, Kd, Kpw, Kiw, Vbus, Ra, Kt, Kb, Imax, tau_d);

%% =========================================================================
%  AFFICHAGE COMPARATIF
%% =========================================================================
figure('Color','w','Name','PID pur vs Cascade (avec perturbation)','Position',[80 40 1150 850]);

% 1. Angle theta
subplot(3,2,1);
plot(t, R_sans.theta_deg,    'r-', 'LineWidth', 1.8); hold on; grid on;
plot(t, R_cascade.theta_deg, 'b-', 'LineWidth', 1.8);
xline(t_pert_debut,'k--','Perturbation');
yline(0,'k:'); ylabel('\theta (deg)');
title('1. Angle du pendule \theta');
legend('Sans cascade (PID pur)','Avec cascade','Location','northeast');

% 2. Vitesse roue phi'
subplot(3,2,2);
plot(t, R_sans.phi_p,    'r-', 'LineWidth', 1.8); hold on; grid on;
plot(t, R_cascade.phi_p, 'b-', 'LineWidth', 1.8);
xline(t_pert_debut,'k--');
yline(0,'k:'); ylabel('d\phi/dt (rad/s)');
title('2. Vitesse de la roue \phi''');
legend('Sans cascade','Avec cascade','Location','northeast');

% 3. Position roue phi
subplot(3,2,3);
plot(t, R_sans.phi_deg,    'r-', 'LineWidth', 1.8); hold on; grid on;
plot(t, R_cascade.phi_deg, 'b-', 'LineWidth', 1.8);
xline(t_pert_debut,'k--');
yline(0,'k:'); ylabel('\phi (deg)'); xlabel('Temps (s)');
title('3. Position angulaire de la roue \phi');
legend('Sans cascade : DÉRIVE','Avec cascade : revient à 0','Location','northwest');

% 4. Tension moteur
subplot(3,2,4);
plot(t, R_sans.V,    'r-', 'LineWidth', 1.8); hold on; grid on;
plot(t, R_cascade.V, 'b-', 'LineWidth', 1.8);
xline(t_pert_debut,'k--');
yline(Vbus,'k--'); yline(-Vbus,'k--');
ylabel('V_m (V)');
title('4. Tension moteur u');
legend('Sans cascade','Avec cascade','Location','northeast');

% 5. Consigne theta_ref
subplot(3,2,5);
plot(t, R_sans.theta_ref_deg,    'r-', 'LineWidth', 1.8); hold on; grid on;
plot(t, R_cascade.theta_ref_deg, 'b-', 'LineWidth', 1.8);
xline(t_pert_debut,'k--');
yline(0,'k:'); ylabel('\theta_{ref} (deg)'); xlabel('Temps (s)');
title('5. Consigne d''angle \theta_{ref}');
legend('Sans cascade (toujours 0)','Avec cascade','Location','northeast');

% 6. Perturbation appliquée
subplot(3,2,6);
plot(t, tau_d, 'm-', 'LineWidth', 2.2); hold on; grid on;
xline(t_pert_debut,'k--');
ylabel('\tau_d (N.m)'); xlabel('Temps (s)');
title('6. Couple perturbateur \tau_d(t)');
ylim([-0.05, max([0.05, Tau_perturb*1.3])]);

sgtitle('Comparaison PID pur (rouge) vs PID en cascade (bleu) — avec perturbation à t=4s');

% Indicateurs de performance
fprintf('\n===== INDICATEURS DE PERFORMANCE =====\n');
fprintf('Perturbation : %.3f N.m entre %.1f s et %.1f s\n', Tau_perturb, t_pert_debut, t_pert_fin);
fprintf('Sans cascade : |phi(final)| = %.2f deg, |phi''(final)| = %.3f rad/s, |V(final)| = %.3f V\n', ...
    abs(R_sans.phi_deg(end)), abs(R_sans.phi_p(end)), abs(R_sans.V(end)));
fprintf('Avec cascade : |phi(final)| = %.2f deg, |phi''(final)| = %.3f rad/s, |V(final)| = %.3f V\n', ...
    abs(R_cascade.phi_deg(end)), abs(R_cascade.phi_p(end)), abs(R_cascade.V(end)));

%% =========================================================================
%  FONCTION DE SIMULATION
%% =========================================================================
function R = simuler(avec_cascade, theta0, dt, T_sim, M, Mg, c1, c2, ...
                     Kp, Ki, Kd, Kpw, Kiw, Vbus, Ra, Kt, Kb, Imax, tau_d)
    N = round(T_sim/dt);
    x = [theta0; 0; 0; 0];       % [theta; theta_p; phi; phi_p]
    int_theta = 0;  int_w = 0;

    R.theta_deg     = zeros(N,1);
    R.theta_p       = zeros(N,1);
    R.phi_deg       = zeros(N,1);
    R.phi_p         = zeros(N,1);
    R.theta_ref_deg = zeros(N,1);
    R.V             = zeros(N,1);
    R.I             = zeros(N,1);

    for k = 1:N
        theta = x(1); theta_p = x(2); phi = x(3); phi_p = x(4);

        % --- Perturbation à l'instant k ---
        if k <= length(tau_d)
            td = tau_d(k);
        else
            td = 0;
        end

        % --- Boucle externe ---
        if avec_cascade
            int_w = max(-200, min(200, int_w + phi_p*dt));
            theta_ref = -(Kpw*phi_p + Kiw*int_w);
            theta_ref = max(deg2rad(-8), min(deg2rad(8), theta_ref));
        else
            theta_ref = 0;
        end

        % --- Boucle interne ---
        err = theta - theta_ref;
        int_cand = max(-0.25, min(0.25, int_theta + err*dt));
        u = Kp*err + Ki*int_cand + Kd*theta_p;

        % --- Saturations tension / courant ---
        vmin = max(-Vbus, Kb*phi_p - Imax*Ra);
        vmax = min( Vbus, Kb*phi_p + Imax*Ra);
        V = max(vmin, min(vmax, u));

        if V == u, int_theta = int_cand; end   % anti-windup

        i_a = (V - Kb*phi_p)/Ra;
        tau = Kt*i_a;

        % --- Sauvegarde ---
        R.theta_deg(k)     = rad2deg(theta);
        R.theta_p(k)       = theta_p;
        R.phi_deg(k)       = rad2deg(phi);
        R.phi_p(k)         = phi_p;
        R.theta_ref_deg(k) = rad2deg(theta_ref);
        R.V(k)             = V;
        R.I(k)             = i_a;

        % --- RK4 (avec perturbation td) ---
        k1 = dyn_IWP(x,             M, Mg, c1, c2, tau, td);
        k2 = dyn_IWP(x + 0.5*dt*k1, M, Mg, c1, c2, tau, td);
        k3 = dyn_IWP(x + 0.5*dt*k2, M, Mg, c1, c2, tau, td);
        k4 = dyn_IWP(x +     dt*k3, M, Mg, c1, c2, tau, td);
        x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    end
end

function dxdt = dyn_IWP(x, M, Mg, c1, c2, tau, td)
    theta_p = x(2);  phi_p = x(4);
    RHS = [-c1*theta_p + Mg*sin(x(1)) + td;
            tau - c2*phi_p];
    acc = M \ RHS;
    dxdt = [theta_p; acc(1); phi_p; acc(2)];
end
