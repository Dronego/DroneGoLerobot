# DroneGo LeRobot — SO-ARM100 Pro

Plateforme expérimentale de robotique DroneGo : télémanipulation, enregistrement de gestes, trajectoires et, à terme, apprentissage par imitation. Ce projet utilise les deux bras du kit Seeed SO-ARM100 Pro (SKU 114993609) et les servomoteurs Feetech STS3215. Il est indépendant de LeRobot pendant la phase de mise au point.

## État au 27 décembre 2026

- 12 servomoteurs adressés (1–6 sur chacun des deux bus), scan collectif réussi à 1 Mbit/s.
- Follower : six articulations assemblées, centrage et calibration individuelle validés sur le matériel.
- Leader : six encodeurs communicants ; L1 mécaniquement désaccouplé, L2–L6 encore à modifier selon la procédure SO-100.
- Servo Manager v0.2 et v0.3 testés sur le matériel. Pas encore de posture globale validée ni de trajectoire multi-axes.
- Matériel testé depuis un MacBook Air, macOS, Python 3.9.6 et PySerial 3.5. Pas besoin de VS Code ni de LeRobot pour cette étape.

## Mise à jour du 28 décembre 2026

- L’assemblage du bras Leader est terminé selon l’opérateur.
- La v0.4 semble fonctionner sur le matériel ; validation détaillée des séquences encore à documenter.
- La v0.5 introduit la calibration passive du Leader ; essai matériel à réaliser.

## Installation et lancement

```bash
git clone https://github.com/Dronego/DroneGoLerobot.git
cd DroneGoLerobot
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python servo_manager_v05.py
```

Ouvrir http://127.0.0.1:8080. Choisir le bras et le port USB approprié, puis connecter en lecture seule. La v0.5 interdit toute écriture série en mode Leader, prend en charge sa calibration passive et ne réalise aucune écriture EEPROM ni centrage automatique.

Simulation (sans matériel) : `python servo_manager_v05.py --demo`.
Autotests : `python servo_manager_v05.py --self-test`, `python servo_manager_v04.py --self-test`, `python servo_manager_v03.py --self-test` et `python servo_manager.py --self-test`.

## Fichiers

- `servo_manager_v05.py` : calibration passive du Leader, indicateur de centrage, capture des trois points et projection Follower avec sens configurable. Testé en simulation. [Guide v0.5](docs/servo-manager-v05.md).
- `servo_manager_v04.py` : postures observées, pilotage normalisé par petits pas, repos global, séquences interpolées supervisées et CSV. Testé en simulation, essai matériel à venir. [Guide v0.4](docs/servo-manager-v04.md).
- `servo_manager_v03.py` : calibration, incréments, positions MIN/MAX/REPOS, inversion du sens des incréments, sauvegarde JSON et contrôle des limites côté serveur.
- `servo_manager.py` : v0.2, outil d'adressage et de centrage individuel avant assemblage. Ne pas utiliser le centrage motorisé sur un bras assemblé ou désaccouplé.
- `archive/` : scripts historiques de scan, adressage et monitorage, reconstitués d'après les scripts utilisés dans la session ; non comparés octet à octet aux fichiers du Mac. La v0.1 ne gère pas la disparition du port USB.
- `calibrations/follower_2026-12-27.json` : calibration réelle archivée (identifiant du port USB neutralisé pour ce dépôt public).
- `docs/2026-12-27-session.md` : journal d'essais et limites constatées.

### Restaurer une calibration archivée

La v0.3 lie la calibration au port USB du Follower. Sur la machine qui pilote le même bras physique, copier le JSON archivé vers `follower_calibration.json`, puis remplacer la valeur `port` par le port exact du Follower affiché dans l'application. Ne jamais écraser une calibration plus récente sans sauvegarde. Ces valeurs ne sont pas génériques : ne pas les réutiliser pour un autre bras ou après un démontage sans recalibrer. Le fichier actif et les journaux locaux sont ignorés par Git.

## Sécurité

Fixer la base, soutenir le bras avant une libération du couple, garder le volume de travail dégagé et prévoir une coupure physique de la puissance. Vérifier la tension sur l'étiquette de chaque servo ; Follower testé à 12 V. Débrancher la puissance avant de modifier les câbles. Les limites logicielles individuelles ne détectent pas les collisions entre axes ; elles ne constituent pas un arrêt de sécurité. La v0.4 propose une interpolation articulaire supervisée, sans contrôle anticollision, synchronisation matérielle ni limitation active d’effort. La téléopération reste à développer. Le bouton COUPLE OFF dépend de la communication et peut entraîner une chute du bras. Quitter le logiciel ne coupe pas automatiquement le couple.

## Sources

- [SO-100 — documentation LeRobot](https://huggingface.co/docs/lerobot/so100)
- [TheRobotStudio — SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)
- [Feetech — SDK SMS_STS](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h)
- [Protocole Feetech](https://github.com/ftservo/ftservo-wiki/blob/main/docs/en/reference/protocol/index.md)
- [LeRobot](https://github.com/huggingface/lerobot)

## Suite

1. Valider une posture globale de repos sans collision.
2. Valider physiquement v0.4 : postures, exécution progressive et télémétrie.
3. Calibrer les six articulations Leader et vérifier la projection v0.5 (assemblage terminé).
4. Téléopération Leader/Follower, puis enregistrement et reproduction.
5. Intégration de vision et apprentissage par imitation.
