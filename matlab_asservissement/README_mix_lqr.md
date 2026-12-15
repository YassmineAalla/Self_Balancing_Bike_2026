# `mix_lqr.m` : figures LQR de la roue simple (V1) et de la roue cylindrique (V2) superposées

Ce script refait **toutes les figures** de `simulation_roue_reaction_V1.m` et `simulation_roue_reaction_V2.m`. Pour chaque figure, il met **la V1 et la V2 sur le même graphique**, ce qui permet de comparer les deux roues d'un coup d'œil.

## Convention de tracé (la même pour toutes les figures)

| | Style |
|---|---|
| **V1** : roue simple (736 g, moto 2,60 kg, $l_{cm}$ = 104,9 mm) | trait **pointillé** `--` |
| **V2** : roue cylindrique (608 g, moto 2,40 kg, $l_{cm}$ = 101,48 mm) | trait **plein** `-` |

La couleur indique le cas : bleu pour +10° ou le LQR, orange pour −10° ou le PID pur. Une croix `x` marque une chute.

## Lancer

1. Placer `mix_lqr.m` dans un dossier et l'ouvrir dans MATLAB.
2. Cliquer sur **Run**.
3. Il faut la Control System Toolbox (`dlqr`). Simulink n'est pas nécessaire.

## Figures produites

| Fichier | Contenu | Figure d'origine (V1 / V2) |
|---|---|---|
| `mix_results_LQR.png` | LQR discret à ±10° : $\theta$, $\dot\theta$, $w$, $u$ | `results_LQR_V1/V2.png` |
| `mix_comparaison_roues.png` | LQR à 10° et à 15° : $\theta$, $w$, $u$ | `comparaison_roues_V1/V2.png` |
| `mix_resultats_pid.png` | PID pur et LQR, départ à 10° : $\theta$, $w$, $u$ | `resultats_pid_V1/V2.png` |
| `mix_perturbation_pid_lqr.png` | PID pur et LQR, 3 poussées de 0,3 N.m : $\theta$, $w$ | `perturbation_pid_lqr_V1/V2.png` |

## Ce qui est calculé

- Pour chaque roue, le script recalcule le modèle ($J_p$, $k_g$, $\theta_{chute}$) et le gain LQR (règle de Bryson, $T_s$ = 1,5 ms), avec les mêmes fonctions que les scripts V1/V2.
- Toutes les courbes viennent de la **boucle discrète du calculateur**, la même que dans les scripts V1/V2. Dans les scripts V1/V2, la figure des poussées vient de Simulink. Ici, elle vient de cette boucle discrète : la chute du PID pur V1 tombe au même instant (7,5 s) et l'écart sur la vitesse de roue reste inférieur à 1 rad/s.
- **Contrôle** : le script calcule l'écart entre les courbes V1 et V2 de chaque figure et s'arrête (`assert`) si elles étaient identiques.

## Console attendue (extraits)

```
V1 roue simple (736 g)       : k_g = 2.6756 N.m/rad, J_p = 3.6861e-02, theta_chute = 30.9 deg, Kr = [191.56 28.416 0.6870]
   LQR 10 deg : w_max = 16.0 rad/s, depassement = 1.22 deg | 15 deg : chute = 1 (t = 0.62 s)
   PID pur 10 deg : w a 5 s = 4.4 rad/s (w_max = 19.0) | poussees : LQR |theta|max = 0.62 deg ; PID chute = 1 (t = 7.53 s)
V2 roue cylindrique (608 g)  : k_g = 2.3892 N.m/rad, J_p = 3.3201e-02, theta_chute = 35.1 deg, Kr = [182.19 27.515 0.6850]
   LQR 10 deg : w_max = 13.3 rad/s, depassement = 1.09 deg | 15 deg : chute = 0 (t = 5.00 s)
   PID pur 10 deg : w a 5 s = 2.9 rad/s (w_max = 16.7) | poussees : LQR |theta|max = 0.62 deg ; PID chute = 0, w final = 31.4 rad/s
Ecart V1 / V2 sur w (LQR 10 deg) : 2.73 rad/s
Ecart V1 / V2 sur w (LQR 15 deg) : 14.32 rad/s
Ecart V1 / V2 sur w (PID 10 deg) : 4.31 rad/s
Ecart V1 / V2 sur w (LQR poussees) : 0.42 rad/s
Ecart V1 / V2 sur w (PID poussees) : 4.41 rad/s
```

## Lecture rapide

- **LQR** : la roue V2 tourne moins vite (13,3 rad/s au lieu de 16,0 rad/s à 10°). À 15°, la V1 tombe à 0,62 s, alors que la V2 redresse la moto.
- **PID pur à 10°** : la roue ne revient au repos avec aucune des deux roues (4,4 rad/s en V1, 2,9 rad/s en V2).
- **Poussées** : le PID pur V1 tombe à 7,5 s. Le PID pur V2 tient, mais sa roue reste à environ 90 % de sa vitesse à vide. Le LQR tient avec les deux roues.
