%% =====================================================================
%%  mix_lqr.m - Gr5 - Moto a roue de reaction
%%  Toutes les figures du script LQR (simulation_roue_reaction_V1/V2.m) avec
%%  la roue simple (V1) et la roue cylindrique (V2) SUPERPOSEES sur chaque graphique.
%%  Convention pour toutes les figures : V1 = roue simple (736 g)      -> trait POINTILLE (--)
%%                                       V2 = roue cylindrique (608 g) -> trait PLEIN (-)
%%  La couleur donne le cas (+10 / -10 deg, LQR / PID) ; le style donne la roue.
%%  Figures produites :
%%    mix_results_LQR.png          LQR discret a +/-10 deg (theta, theta', w, u)
%%    mix_comparaison_roues.png    LQR a 10 deg et a 15 deg
%%    mix_resultats_pid.png        PID pur et LQR, depart a 10 deg
%%    mix_perturbation_pid_lqr.png PID pur et LQR, 3 poussees de 0,3 N.m (t = 1, 4, 7 s)
%%  Necessite : Control System Toolbox (dlqr). Pas besoin de Simulink :
%%  toutes les courbes viennent de la boucle discrete du calculateur (Ts = 1,5 ms),
%%  la meme que dans simulation_roue_reaction_V1/V2.m.
%% =====================================================================
clear; close all; clc
try, pkg load control; catch, end            %#ok<*CTCH> (Octave seulement)
ici = fileparts(mfilename('fullpath')); if isempty(ici), ici = pwd; end
cd(ici);
for f = {'mix_results_LQR.png','mix_comparaison_roues.png','mix_resultats_pid.png','mix_perturbation_pid_lqr.png'}
    if exist(fullfile(ici,f{1}),'file'), delete(fullfile(ici,f{1})); end
end

%% 1. Parametres communs (identiques aux scripts V1 et V2)
P.g     = 9.81;
P.l2    = 0.1401;                 % hauteur du centre de la roue [m]
P.MAXU  = 12;                     % tension maximale [V]
P.Ts    = 1.5e-3;                 % periode d'echantillonnage [s]
P.bry   = [5 0.5 4 12];           % regle de Bryson [theta (deg), theta' (rad/s), w / w_service, u (V)]
P.tau_boite = 25*0.0980665;       % couple max de la boite 37D [N.m]
P.retard = 0;
P.pert_couple = 0; P.pert_duree = 0.1; P.pert_instants = [1 4 7];
P.k_service = 0.95;
th_spec = 10;                     % depart incline [deg]
th2     = 15;                     % second depart (figure de comparaison des roues) [deg]
pert_Nm = 0.3;                    % poussees [N.m]
pid     = [80 400 3];             % PID pur : Kp, Ki, Kd (meme reglage que les scripts V1/V2)
% Les deux roues (CAO SolidWorks) : nom, m_w, J_2, m_p, l_cm, J_O
VERSIONS = { ...
  'V1 roue simple (736 g)',      0.73596, 0.00477681297, 2.60, 0.1049,  0.0416374 ; ...
  'V2 roue cylindrique (608 g)', 0.60764, 0.00500505521, 2.40, 0.10148, 0.03820593 };
st = {'--','-'};                  % style : V1 pointille, V2 plein
lw = 1.5;
c1 = [0.00 0.45 0.74];            % bleu   (+10 deg ou LQR)
c2 = [0.85 0.33 0.10];            % orange (-10 deg ou PID)

%% 2. Simulations pour chaque roue (moteur 30:1, gain LQR recalcule pour chaque roue)
for v = 1:2
    Pv = roue(P, VERSIONS{v,6}, VERSIONS{v,2}, VERSIONS{v,3}, VERSIONS{v,4}, VERSIONS{v,5});
    Pm = motor_model(Pv, 14*0.0980665, 330);  Pm.w_service = P.k_service*Pm.wnl;
    [A,B,Jp,J2,kg] = plant(Pm.mw0,Pm);
    D(v).P   = Pm;                                       %#ok<SAGROW>
    D(v).Kr  = lqr_gain(A,B,Pm,Pm.w_service);
    D(v).thc = seuil_chute(Pm.tau_max,kg);
    D(v).Rp10 = simulate(Pm.mw0,  th_spec, 5, Pm, Pm.w_service);        % LQR +10 deg
    D(v).Rm10 = simulate(Pm.mw0, -th_spec, 5, Pm, Pm.w_service);        % LQR -10 deg
    D(v).R15  = simulate(Pm.mw0,  th2,     5, Pm, Pm.w_service);        % LQR +15 deg
    D(v).Rpid = simulate(Pm.mw0,  th_spec, 5, Pm, Pm.w_service, pid);   % PID pur +10 deg
    Q_ = Pm; Q_.pert_couple = pert_Nm;
    D(v).Lq = simulate(Q_.mw0, 0, 10, Q_, Q_.w_service);                % LQR, 3 poussees
    D(v).Pq = simulate(Q_.mw0, 0, 10, Q_, Q_.w_service, pid);           % PID pur, 3 poussees
    fprintf('%-28s : k_g = %.4f N.m/rad, J_p = %.4e, theta_chute = %.1f deg, Kr = [%.2f %.3f %.4f]\n', ...
        VERSIONS{v,1}, kg, Jp, D(v).thc, D(v).Kr);
    fprintf('   LQR 10 deg : w_max = %.1f rad/s, depassement = %.2f deg | 15 deg : chute = %d (t = %.2f s)\n', ...
        D(v).Rp10.wmax, -min(rad2deg(D(v).Rp10.x(:,1))), D(v).R15.fell, D(v).R15.t(end));
    fprintf('   PID pur 10 deg : w a 5 s = %.1f rad/s (w_max = %.1f) | poussees : LQR |theta|max = %.2f deg ; PID chute = %d (t = %.2f s), w final = %.1f rad/s\n', ...
        D(v).Rpid.x(end,3), D(v).Rpid.wmax, max(abs(rad2deg(D(v).Lq.x(:,1)))), D(v).Pq.fell, D(v).Pq.t(end), D(v).Pq.x(end,3));
end
% Controle : les courbes V1 et V2 doivent etre differentes sur chaque figure
ecart = @(Ra,Rb) max(abs(Ra.x(1:min(end,size(Rb.x,1)),3) - Rb.x(1:min(end,size(Ra.x,1)),3)));
noms = {'LQR 10 deg','LQR 15 deg','PID 10 deg','LQR poussees','PID poussees'};
ec = [ecart(D(1).Rp10,D(2).Rp10), ecart(D(1).R15,D(2).R15), ecart(D(1).Rpid,D(2).Rpid), ecart(D(1).Lq,D(2).Lq), ecart(D(1).Pq,D(2).Pq)];
for k = 1:numel(ec), fprintf('Ecart V1 / V2 sur w (%s) : %.2f rad/s\n', noms{k}, ec(k)); end
assert(all(ec > 0.05), 'Courbes V1 et V2 identiques : verifier les parametres des roues.');

%% 3. Figure 1 : LQR discret a +/-10 deg
figure('Color','w','Position',[60 60 1000 760]);
etiq = {'\theta (deg)','\theta'' (rad/s)','vitesse roue relative w (rad/s)','tension u (V)'};
for j = 1:4
    subplot(4,1,j); hold on; grid on; ylabel(etiq{j});
    for v = 1:2
        for s = 1:2
            if s == 1, R = D(v).Rp10; c = c1; else, R = D(v).Rm10; c = c2; end
            switch j
                case 1, y = rad2deg(R.x(:,1)); case 2, y = R.x(:,2); case 3, y = R.x(:,3); otherwise, y = [];
            end
            if j < 4, plot(R.t, y, st{v}, 'Color', c, 'LineWidth', lw);
            else, stairs(R.t(1:end-1), R.u, st{v}, 'Color', c, 'LineWidth', lw); end
        end
    end
    if j == 3, yline(D(1).P.w_service,'k:','w_{service}'); yline(-D(1).P.w_service,'k:'); end
    xlim([0 5]);
end
xlabel('t (s)');
subplot(4,1,1);
legend({'V1 +10 deg','V1 -10 deg','V2 +10 deg','V2 -10 deg'},'Location','northeast');
sgtitle(sprintf('LQR discret 30:1, \\pm%d deg : V1 roue simple (--, Kr = [%.1f %.2f %.3f]) / V2 roue cylindrique (-, Kr = [%.1f %.2f %.3f])', ...
    th_spec, D(1).Kr, D(2).Kr));
exportgraphics(gcf,'mix_results_LQR.png','Resolution',200);

%% 4. Figure 2 : comparaison des roues, LQR a 10 deg et a 15 deg
figure('Color','w','Position',[120 60 1200 700]);
etiq = {'\theta (deg)','vitesse roue relative w (rad/s)','tension u (V)'};
cas = {'Rp10','R15'}; tit = {sprintf('depart a %d deg',th_spec), sprintf('depart a %d deg',th2)};
for j = 1:3
    for c = 1:2
        subplot(3,2,(j-1)*2+c); hold on; grid on;
        for v = 1:2
            R = D(v).(cas{c}); col = c1*(v==1) + c2*(v==2);
            if j == 1, plot(R.t,rad2deg(R.x(:,1)),st{v},'Color',col,'LineWidth',lw);
            elseif j == 2, plot(R.t,R.x(:,3),st{v},'Color',col,'LineWidth',lw);
            else, stairs(R.t(1:end-1),R.u,st{v},'Color',col,'LineWidth',lw); end
        end
        if j == 2, yline(D(1).P.wnl,'k:','w_{nl}'); end
        if j == 1, title(tit{c}); if c == 1, legend(VERSIONS(:,1),'Location','northeast'); end, end
        if c == 1, ylabel(etiq{j}); end
        if j == 3, xlabel('t (s)'); end
        xlim([0 2]);
    end
end
sgtitle('LQR (modele et gain recalcules pour chaque roue) : V1 roue simple (--) / V2 roue cylindrique (-)');
exportgraphics(gcf,'mix_comparaison_roues.png','Resolution',200);

%% 5. Figure 3 : PID pur et LQR, depart a 10 deg
figure('Color','w','Position',[140 80 900 700]);
etiq = {'\theta (deg)','w roue (rad/s)','tension (V)'};
for j = 1:3
    subplot(3,1,j); hold on; grid on; ylabel(etiq{j});
    for v = 1:2
        for s = 1:2
            if s == 1, R = D(v).Rp10; c = c1; else, R = D(v).Rpid; c = c2; end
            if j == 1, plot(R.t,rad2deg(R.x(:,1)),st{v},'Color',c,'LineWidth',lw);
            elseif j == 2, plot(R.t,R.x(:,3),st{v},'Color',c,'LineWidth',lw);
            else, stairs(R.t(1:end-1),R.u,st{v},'Color',c,'LineWidth',lw); end
        end
    end
    xlim([0 5]);
end
xlabel('t (s)'); subplot(3,1,1); legend({'V1 LQR','V1 PID pur','V2 LQR','V2 PID pur'},'Location','northeast');
sgtitle(sprintf('PID pur et LQR, depart a %d deg : V1 roue simple (--) / V2 roue cylindrique (-)', th_spec));
exportgraphics(gcf,'mix_resultats_pid.png','Resolution',200);

%% 6. Figure 4 : PID pur et LQR sous 3 poussees de 0,3 N.m
figure('Color','w','Position',[160 100 1000 620]);
for j = 1:2
    subplot(2,1,j); hold on; grid on;
    for v = 1:2
        for s = 1:2
            if s == 1, R = D(v).Lq; c = c1; else, R = D(v).Pq; c = c2; end
            if j == 1, y = rad2deg(R.x(:,1)); else, y = R.x(:,3); end
            plot(R.t, y, st{v}, 'Color', c, 'LineWidth', lw);
            if s == 2 && R.fell, plot(R.t(end), y(end), 'x', 'Color', c, 'MarkerSize', 10, 'LineWidth', 2, 'HandleVisibility', 'off'); end
        end
    end
    xline([1 4 7],':','HandleVisibility','off'); xlim([0 10]);
    if j == 1
        for v = 1:2
            yline( D(v).thc, ['r' st{v}], 'HandleVisibility','off'); yline(-D(v).thc, ['r' st{v}], 'HandleVisibility','off');
        end
        ylabel('\theta (deg)'); ylim([-max([D.thc])-3, max([D.thc])+3]);
        legend({'V1 LQR','V1 PID pur','V2 LQR','V2 PID pur'},'Location','southwest');
    else
        yline(D(1).P.wnl,'k--','w_{nl}'); yline(-D(1).P.wnl,'k--');
        ylabel('vitesse roue w (rad/s)'); xlabel('t (s)');
    end
end
sgtitle(sprintf('3 poussees de %.1f N.m (t = 1, 4, 7 s) : V1 roue simple (--) / V2 roue cylindrique (-) ; x = chute ; tirets rouges = \\pm\\theta_{chute}', pert_Nm));
exportgraphics(gcf,'mix_perturbation_pid_lqr.png','Resolution',200);
fprintf('\nFigures ecrites : mix_results_LQR.png, mix_comparaison_roues.png, mix_resultats_pid.png, mix_perturbation_pid_lqr.png\n');

%% ======================================================================
%% FONCTIONS LOCALES (identiques a simulation_roue_reaction_V1/V2.m)
%% ======================================================================
function p = perturbation(t,P)
    % couple de perturbation sur le chassis a l'instant t (creneaux de P.pert_duree aux instants P.pert_instants)
    p = 0;
    if P.pert_couple ~= 0 && any(t >= P.pert_instants & t < P.pert_instants + P.pert_duree), p = P.pert_couple; end
end

function P = roue(P, J_O, mw, J2, m_p, l_cm)
    % parametres d'une version de la roue (CAO) : m_p, l_cm et J_O sont ceux de la moto
    % entiere, roue comprise ; ils changent avec la roue
    P.m_p = m_p;  P.l_cm = l_cm;
    P.J_O = J_O;  P.mw0 = mw;  P.J20 = J2;
    P.kappa = J2/mw;                          % rapport inertie / masse de la roue
    P.Jc = J_O - J2 - mw*P.l2^2;              % inertie du chassis seul (au pivot)
    P.Sc = P.m_p*P.l_cm - mw*P.l2;            % moment statique du chassis seul
end

function Pm = motor_model(P,tau_s,rpm)
    % modele equivalent ramene a la sortie du reducteur : tau = ku*u - be*w
    Pm = P;
    Pm.tau_s = tau_s;  Pm.wnl = rpm*2*pi/60;
    Pm.ku = tau_s/P.MAXU;  Pm.be = tau_s/Pm.wnl;
    Pm.mw0 = P.mw0;
    Pm.tau_max = min(tau_s, P.tau_boite);  % couple reellement disponible (calage ou limite de la boite)
end

function th = seuil_chute(tau_max,kg)
    % angle (deg) au-dela duquel le couple de gravite k_g*sin(theta) depasse le couple
    % maximal du moteur : la moto ne peut plus etre redressee.
    th = rad2deg(asin(min(1, tau_max/kg)));
end

function [A,B,Jp,J2,kg] = plant(mw,P)
    % Pendule inverse a roue de reaction autour de l'axe de roulis au sol.
    % Chassis fixe, seule la roue de reaction change de masse.
    J2 = P.kappa*mw;
    Jp = P.Jc + mw*P.l2^2;
    S  = P.Sc + mw*P.l2;
    kg = S*P.g;
    [A,B] = matrices(Jp,J2,kg,P);
end

function [A,B] = matrices(Jp,J2,kg,P)
    % modele linearise, etat x = [theta; theta'; w], entree u (tension)
    ag = kg/Jp;  iJ = 1/J2 + 1/Jp;
    A = [0 1 0; ag 0 P.be/Jp; -ag 0 -P.be*iJ];
    B = [0; -P.ku/Jp; P.ku*iJ];
end

function [Ad,Bd] = discretiser(A,B,Ts)
    % discretisation exacte avec bloqueur d'ordre zero (u constant sur Ts)
    M  = expm([A B; zeros(1,4)]*Ts);
    Ad = M(1:3,1:3);  Bd = M(1:3,4);
end

function K = lqr_gain(A,B,P,wb)
    [Ad,Bd] = discretiser(A,B,P.Ts);
    % Regle de Bryson : chaque grandeur est divisee par l'ecart maximal que l'on
    % accepte pour elle, Q = diag(1/x_max^2), R = 1/u_max^2. Ainsi chaque terme du
    % critere J = sum(x'Qx + u'Ru) vaut 1 quand la grandeur atteint sa limite.
    % Reglage retenu (limite le depassement de theta sous 0) :
    %   theta_max = 5 deg, theta_dot_max = 0,5 rad/s, w_max = 4*w_service, u_max = 12 V.
    % Diminuer un x_max (ou u_max) rend la regulation de cette grandeur plus serree.
    Q  = diag([1/deg2rad(P.bry(1))^2, 1/P.bry(2)^2, 1/(P.bry(3)*wb)^2]);
    R  = 1/P.bry(4)^2;
    K  = -dlqr(Ad,Bd,Q,R);                         % u = K*x
end

function R = simulate(mw,th0_deg,T,P,wsvc,pid)
    [A,B,Jp,J2,kg] = plant(mw,P);
    Kr = lqr_gain(A,B,P,wsvc);
    if nargin < 6, pid = []; end
    R = integrate(mw,th0_deg,T,P,wsvc,Jp,J2,kg,Kr,pid,A,B);
end

function R = integrate(~,th0_deg,T,P,wsvc,Jp,J2,kg,Kr,pid,~,~)
    % Simulation du modele discret de la boucle LQR : x(k+1) = Ad x(k) + Bd u(k),
    % u constant sur chaque periode Ts (exactement ce que fait le calculateur).
    % Ad, Bd sont ceux du systeme REEL simule (Jp, J2, kg), le gain Kr celui du modele nominal.
    [A,B] = matrices(Jp,J2,kg,P);
    [Ad,Bd] = discretiser(A,B,P.Ts);
    [~,Bp]  = discretiser(A,[0; 1/Jp; -1/Jp],P.Ts);  % entree de perturbation (couple sur le chassis)
    N = round(T/P.Ts); h = P.Ts;
    X = zeros(N+1,3); U = zeros(N,1);
    x = [deg2rad(th0_deg); 0; 0]; X(1,:) = x';
    th_chute = deg2rad(seuil_chute(P.tau_max, kg));   % kg = gain de gravite REEL du cas simule
    fell = false; nf = N; somme = 0;
    nr = P.retard;
    file_u = zeros(nr+1,1);
    for k = 1:N
        xm = x;                                   % etat mesure
        if isempty(pid)
            uc = Kr*xm;
            usat = max(-P.MAXU, min(P.MAXU, uc));
        else
            uc = pid(1)*xm(1) + pid(2)*somme + pid(3)*xm(2);
            usat = max(-P.MAXU, min(P.MAXU, uc));
            if uc == usat || sign(uc) ~= sign(xm(1))     % anti-windup (clamping)
                somme = somme + xm(1)*h;
            end
        end
        file_u = [file_u(2:end); usat];
        u = file_u(1);
        % limite de couple (calage ou boite) : |tau| = |ku u - be w| <= tau_max
        u = max((P.be*x(3) - P.tau_max)/P.ku, min((P.be*x(3) + P.tau_max)/P.ku, u));
        U(k) = u;
        x = Ad*x + Bd*u + Bp*perturbation((k-1)*h, P);
        X(k+1,:) = x';
        if abs(x(1)) > th_chute, fell = true; nf = k; break; end
    end
    R.t = (0:nf)'*P.Ts; R.x = X(1:nf+1,:); R.u = U(1:nf); R.fell = fell;
    R.wmax = max(abs(R.x(:,3)));
    i0 = find(sign(th0_deg)*R.x(:,1) <= 0, 1);
    if isempty(i0), R.t_cross = Inf; else, R.t_cross = R.t(i0); end
    tau = P.ku*R.u - P.be*R.x(1:end-1,3);
    R.taumax = min(max(abs(tau)), P.tau_max); R.taurms = sqrt(mean(tau.^2));
    R.ok = ~fell && abs(rad2deg(R.x(end,1))) < 0.5 && R.wmax < wsvc && abs(R.x(end,3)) < 1.0;
end
