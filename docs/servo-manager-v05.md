# Servo Manager v0.5 — Calibration passive du Leader

28 décembre 2026. Le Leader SO-ARM100 est assemblé selon l'opérateur. Cette version conserve les fonctions Follower v0.4 et introduit un mode Leader en lecture seule, sans téléopération.

## Démarrage

Depuis le dossier où se trouvent les versions précédentes et `follower_calibration.json` :

```bash
source .venv/bin/activate
python servo_manager_v05.py
```

Ouvrir http://127.0.0.1:8080. Choisir Leader et identifier physiquement son port USB. Alimenter sa carte à la tension adaptée aux étiquettes des moteurs. Aucun ordre de couple, de position ou d'EEPROM n'est envoyé en mode Leader. Si un couple est signalé actif, la capture est bloquée : couper la puissance et vérifier.

## Calibration

1. Vérifier les six encodeurs et la fluidité des articulations. L'indicateur 2048 ±5 pas sert uniquement à contrôler le centrage, pas à définir systématiquement le repos.
2. Pour chaque axe, soutenir le bras et explorer doucement sa course utile, sans forcer les butées et sans tendre les câbles. Capturer MIN à la plus petite valeur brute, MAX à la plus grande.
3. Capturer REPOS à une posture physique correspondant au point de référence de l'axe du Follower (cf. calibration actuelle). Il doit être strictement à l'intérieur de l'intervalle avec au moins 10 pas de marge de chaque côté.
4. Comparer les sens physiques des deux articulations. Choisir « Même sens » si une augmentation de l'encodeur Leader correspond à une augmentation de l'encodeur Follower, sinon « Inversé ». Ne pas supposer que les six sens sont identiques.
5. Valider. Chaque capture mesure trois lectures stables ; une dispersion >4 pas, un statut matériel, un couple actif ou un passage 4095/0 détecté bloque la capture.
6. La projection indicative du Follower est affichée dès que l'axe est validé et sa référence Follower disponible. Elle ne commande rien.

Une course traversant le passage numérique 4095/0 n'est pas prise en charge par v0.5 : réindexer mécaniquement hors tension ou limiter la course, réinitialiser cet axe et recalibrer. Le détecteur suppose une manipulation lente et un échantillonnage continu ; il ne garantit pas de détecter un passage effectué entre deux lectures.

## Correspondance

Mapping linéaire par morceaux : MIN Leader → MIN Follower (ou MAX si inversé), REPOS → REPOS Follower, MAX Leader → MAX Follower (ou MIN si inversé). Pas d'extrapolation hors course. Les points doivent correspondre à des postures physiques comparables. La projection en pas est uniquement calculée : elle ne garantit pas la précision géométrique ni l'absence de collision. Les deux cartes ne sont pas encore utilisées simultanément.

## Fichiers

- `leader_calibration.json` : propre au Leader, lié au port USB, sauvegardé après chaque action.
- `follower_calibration.json` : lu comme référence, non modifié par la calibration du Leader.
- `servo_manager_v05.log` : journal local.
- Les fichiers de programme Follower v0.4 restent compatibles.

Les fichiers personnels sont ignorés par Git. Archiver une copie datée après validation des six axes. Si le port change, vérifier l'identité physique avant d'adapter le JSON.

## Tests

`python servo_manager_v05.py --self-test` : tests hérités v0.3/v0.4, nouveaux tests de calibration passive, rechargement, mapping trois points et inversion, blocage des écritures, détection de rollover et refus du couple actif. HTTP et syntaxe JavaScript testés en simulation. Validation physique v0.5 à réaliser. Version v0.6 prévue : double bus, comparaison des positions et téléopération progressive avec surveillance.
