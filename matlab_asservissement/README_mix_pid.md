# `mix_pid.m` : figures PID de la roue simple (V1) et de la roue cylindrique (V2) superposées

Ce script refait **toutes les figures** de `simulation_simple_PID_V1.m` et `simulation_simple_PID_V2.m`. Pour chaque figure, il met **la V1 et la V2 sur le même graphique**.

## Convention de tracé (la même que `mix_lqr.m`)

| | Style |
|---|---|
| **V1** : roue simple (736 g) | trait **pointillé** `--` |
| **V2** : roue cylindrique (608 g) | trait **plein** `-` |

Les couleurs indiquent la commande :
- orange : PID pur ;
- bleu : PID cascade, ou départ à +10° sur la figure 1 ;
- vert : LQR ;
- bleu clair fin : $\theta_{ref}$ du PID cascade.

Une croix `x` marque une chute.

## Lancer

1. Placer `mix_pid.m` dans un dossier et l'ouvrir dans MATLAB.
2. Cliquer sur **Run**.
3. Aucune toolbox n'est nécessaire, ni Simulink ni la Control System Toolbox. Le calcul dure environ 10 à 30 s.

## Figures produites

| Fichier | Contenu | Figure d'origine (V1 / V2) |
|---|---|---|
| `mix_PID_essai_10deg.png` | PID pur, départ à ±10° : $\theta$, $w$, $u$ | `PID_essai_10deg_V1/V2.png` |
| `mix_PID_essai_perturbation.png` | PID pur et LQR, 3 poussées de 0,3 N.m : $\theta$, $w$ | `PID_essai_perturbation_V1/V2.png` |
| `mix_PID_cascade_vs_simple.png` | PID cascade et PID pur : départ à 10° (à gauche) et 3 poussées (à droite) | `PID_cascade_vs_simple_V1/V2.png` |
| `mix_PID_cascade_vs_LQR.png` | PID cascade et LQR, 3 poussées : $\theta$, $w$, $u$ | `PID_cascade_vs_LQR_V1/V2.png` |

## Ce qui est calculé

- **Mêmes données que les scripts V1/V2** : CAO de chaque roue ($m_p$, $l_{cm}$, $J_O$, $J_2$), moteur 30:1, PID ($K_p$ = 80, $K_i$ = 400, $K_d$ = 3, $N_f$ = 100), boucle externe du cascade ($K_{pw}$ = 0,003, $K_{iw}$ = 0,001, ±8°) et gain LQR de chaque roue.
- **Figures 1 et 2** : dans les scripts V1/V2, le PID pur est simulé dans Simulink. Ici, il est simulé en **temps continu** (Runge-Kutta 4, pas de 0,1 ms), avec les mêmes réglages que le bloc PID de Simulink : dérivée filtrée, saturation ±12 V et anti-emballement par clamping. Les résultats sont les mêmes qu'avec Simulink : roue à 7,2 rad/s (V1) et 5,1 rad/s (V2) après le départ à 10°, chute du PID V1 à 7,5 s sous les poussées.
- **Figures 3 et 4** : même boucle discrète ($T_s$ = 1,5 ms) que dans les scripts V1/V2.
- Le script affiche, pour chaque roue, les bornes de Routh du PID pur et les pôles du PID cascade.
- **Contrôle** : il vérifie que les courbes V1 et V2 sont différentes (`assert`).

## Console attendue (extraits)

```
V1 roue simple (736 g)       : Mg = 2.6756 N.m/rad ; J_p = 3.6861e-02 ; J_2 = 4.7768e-03 ; theta_chute = 30.9 deg
   Routh : Kp_min = 23.4 ; Ki_min = 194 ; Ki_max = 1254 | poles cascade : [-0.375 -2.95 -7.37 -3.83-11.3i -3.83+11.3i -60.2]
   PID pur (continu) 10 deg : w a 8 s = 7.19 rad/s ; poussees : chute = 1 (t = 7.53 s)
   LQR poussees : |theta|max = 0.62 deg ; |w|max = 7.5 ; |u|max = 5.3 V
   PID cascade poussees : |theta|max = 3.25 deg ; |w|max = 13.4 ; |u|max = 7.0 V
V2 roue cylindrique (608 g)  : Mg = 2.3892 N.m/rad ; J_p = 3.3201e-02 ; J_2 = 5.0051e-03 ; theta_chute = 35.1 deg
   Routh : Kp_min = 20.9 ; Ki_min = 166 ; Ki_max = 1317 | poles cascade : [-0.397 -2.07 -7.52 -4.97-12.5i -4.97+12.5i -59.2]
   PID pur (continu) 10 deg : w a 8 s = 5.05 rad/s ; poussees : chute = 0, w final = 31.2 rad/s
   LQR poussees : |theta|max = 0.62 deg ; |w|max = 7.2 ; |u|max = 5.2 V
   PID cascade poussees : |theta|max = 2.88 deg ; |w|max = 12.2 ; |u|max = 6.8 V
Ecarts V1 / V2 sur w : PID 10 deg 4.23 ; PID poussees 4.30 ; LQR poussees 0.42 ; cascade 10 deg 6.06 ; cascade poussees 2.34 rad/s
```

## Lecture rapide

- **PID pur** : la roue garde une vitesse avec les deux roues (7,2 rad/s en V1, 5,1 rad/s en V2). Sous les poussées, il tombe en V1 (7,5 s) mais tient en V2, avec une roue à 90 % de sa vitesse à vide.
- **PID cascade** : il ramène la roue au repos avec les deux roues, avec un peu plus de marge en V2 (2,88° et 12,2 rad/s, au lieu de 3,25° et 13,4 rad/s).
- **LQR** : il reste le meilleur avec les deux roues (0,62°, roue à 7,2 ou 7,5 rad/s au plus).
