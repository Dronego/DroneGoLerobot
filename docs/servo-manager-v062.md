# DroneGo Servo Manager v0.6.2 — stabilisation de récupération

## Essai matériel du 28 décembre 2026

Trois tentatives v0.6.1 ont fait progresser F2 : consignes 1974, 1980, 1985 ; dernières positions observées respectivement 1970, 1976, 1980. Dernière télémétrie : couple ON, vitesse 0, mouvement false, tension 12 V, température 40 °C, charge brute -48, courant brut 1, erreur/statut 0/0. Position réelle 1980, minimum logiciel 2023 ; écart de récupération 43 pas. L2 est à 1895, dans sa plage. Les autres axes Follower sont dans leurs plages ; tous les couples Follower sont ON et ceux du Leader OFF.

Le seuil de stabilisation de trois pas ne permettait pas de considérer un écart résiduel de quatre ou cinq pas comme stable. La télémétrie est compatible avec un petit écart statique ; elle n'établit pas à elle seule une cause mécanique ou une absence de danger.

## Correction

- Tolérance de stabilisation de six pas uniquement pour la récupération ; arrêt du mouvement et vitesse brute nulle exigés.
- Chaque pas demandé doit donner une progression réelle vers la plage, et reste limité à dix pas bruts. Refus des dérives, dépassements, absence de progression, écart excessif ou délai de cinq secondes.
- Marge de cible de huit pas à l'intérieur de la plage, limitée à la calibration, pour permettre le retour réel malgré un petit écart de suivi. Fin seulement si position réelle et consigne sont toutes deux dans la plage calibrée.
- Vitesse brute 20, accélération 3, pas exclusivement manuels, calibrations et limites matérielles inchangées. Aucun ordre au Leader. Aucun changement de gains ni EEPROM.
- Affichage de la consigne et de son écart ; diagnostic détaillé en cas de temporisation.

## Vérification

Autotests hérités, syntaxe Python 3.9 et JavaScript vérifiées. Scénario simulé avec arrêt à cinq pas de chaque consigne : 1980 → 2025 en neuf clics (dernière consigne 2030). Test d'un blocage réel simulé : arrêt et verrouillage après délai, couple conservé. Pas encore d'essai matériel v0.6.2.

## Procédure

Soutenir le Follower avant toute manipulation, vérifier le dégagement et l'absence de butée. Arrêter v0.6.1, lancer v0.6.2 puis réidentifier les ports, autoriser et reprendre la récupération seulement si la position actuelle est mécaniquement sûre. Attendre la stabilisation à chaque pas. Si bruit, effort anormal ou résistance : interrompre, soutenir et inspecter la mécanique. Quitter le programme ne supprime pas le couple. La présence d'un écart statique faible n'est pas une garantie de sécurité mécanique.
