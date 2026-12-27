# Servo Manager v0.4 — Postures et séquences supervisées

## Démarrer

Dans le dossier de travail existant contenant `follower_calibration.json`, placer `servo_manager_v04.py`. Arrêter le serveur précédent, garder le bras soutenu et lancer :

```bash
source .venv/bin/activate
python servo_manager_v04.py
```

Ouvrir http://127.0.0.1:8080, sélectionner Follower et le port correspondant. La calibration v0.3 est lue sans modification automatique. Vérifier les six axes et leur calibration. Aucun mouvement au démarrage.

## Apprentissage d'une séquence simple

1. Vérifier physiquement les dégagements et soutenir le bras. Autoriser les commandes. Activer les couples un par un ; la commande de couple peut produire un mouvement.
2. Capturer une posture stable et observée, par exemple A. Si elle correspond à un repos global effectivement vérifié, la définir comme telle.
3. Sélectionner un axe et utiliser les déplacements incrémentaux du mode maintenance, ou choisir une consigne normalisée 0–100 % (le curseur seul ne commande rien). Cliquer « Avancer vers % » pour avancer de 20 pas maximum.
4. Capturer B après un petit déplacement, uniquement après stabilisation des six axes.
5. Ajouter A puis B à la séquence. Préparer la séquence (aucun ordre de déplacement n'est encore envoyé). Vérifier que les positions et le chemin envisagé sont dégagés.
6. Cliquer « Un pas » pour exécuter au plus un incrément interpolé de 20 pas par axe et attendre son retour de position. Répéter en surveillant l'ensemble du bras.
7. La lecture continue n'est destinée qu'aux trajets déjà vérifiés, sous surveillance directe. Elle requiert une confirmation. La fermeture de l'onglet empêche de nouvelles requêtes de mouvement ; la dernière consigne envoyée peut finir.
8. « Interrompre » annule les prochaines consignes sans libérer le couple. Pour repartir, préparer un nouveau trajet depuis la posture réellement constatée. COUPLE OFF est distinct : il peut provoquer une chute ; soutenir le bras. Prévoir une coupure physique appropriée.

Les six couples doivent être actifs et les six positions stabilisées pour enregistrer ou préparer un programme. La posture de repos globale est une posture réellement enregistrée, pas la combinaison automatique des repos individuels.

## Données

- `follower_calibration.json` : format v0.3 existant, inchangé.
- `follower_program.json` : postures, liste de séquence, repos global, port USB, empreinte SHA-256 de la calibration. Si la calibration ou le port change, archiver le programme et repartir avec un fichier neuf. Ne pas réutiliser un programme avec un autre bras.
- `follower_program.csv` : instantanés horodatés de télémétrie avant chaque pas et après stabilisation ; vitesse, charge et courant bruts.
- `servo_manager_v04.log` : journal d'opérations.

## Limites

Interpolation linéaire en coordonnées articulaires, consignes série envoyées successivement (pas de synchronisation matérielle ni contrôle cartésien). Écart de suivi toléré : 8 pas ; chaque nouvelle consigne a un écart maximal de 28 pas par rapport à la position réelle, dont 20 pas d'interpolation et 8 de tolérance. Délai de stabilisation maximum : 8 s. En cas de défaut/absence de communication ou dépassement de course, les nouvelles consignes sont bloquées ; les axes conservent leur dernier état de couple. Les limites individuelles ne modélisent ni les collisions entre axes, ni les obstacles, ni les charges admissibles. Pas de préhension à effort régulé.

## Validation logicielle

`python servo_manager_v04.py --self-test` : tests de calibration hérités, postures, repos global, sauvegarde et relecture JSON, interpolation, interruption, rejet en cas de défaut. Tests HTTP et syntaxe JavaScript réalisés en simulation. Syntaxe Python 3.9 analysée. Essai matériel v0.4 encore à faire.
