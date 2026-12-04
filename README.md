# Shroommate — piloter une lampe « champignon » depuis Home Assistant (ESP32)

Une lampe de chevet à **six boutons tactiles** (champignon, triangle, rond, flèches haut/bas,
flèche droite) ne communique qu'avec sa propre carte LED, par un **unique fil `KEY`**. Ce projet
place un **ESP32 en série sur ce fil** : il relaie les appuis physiques vers la carte LED sans les
déformer, et il peut **émettre les mêmes trames** pour que Home Assistant pilote la lampe.

Aucune soudure sur la carte LED, aucune modification du firmware d'origine : on coupe le fil `KEY`,
on met l'ESP32 entre les deux extrémités, terminé.

> Ce dépôt publie une configuration **générique**. Les identifiants WiFi, la clé de chiffrement de
> l'API et le nom de vos réseaux ne sont **pas** dedans : ils vont dans `secrets.yaml`, qui n'est
> jamais versionné (voir `secrets.yaml.example`).

## 1. Le principe

```
   PCB boutons ──G04──► ESP32 ──G18──► carte LED
   (fil KEY)            (relais + injection)
```

- **G04** (GPIO4) : entrée, le fil `KEY` qui **vient** du PCB des boutons.
- **G18** (GPIO18) : sortie, le fil `KEY` qui **part** vers la carte LED.

Le fil d'origine est coupé ; les deux bouts vont sur l'ESP32.

Deux fonctions tournent en parallèle :

1. **relais temps réel G04 → G18**, en interruption matérielle (écriture directe des registres
   `W1TS`/`W1TC`). Le WiFi ne peut donc pas déformer un appui : c'est ce qui corrigeait les faux
   allumages d'une première version en boucle logicielle ;
2. **émission de commandes** : l'ESP32 rejoue la trame d'un « cran long » sur G18 à la position du
   bouton voulu, exactement comme si on avait appuyé.

La **seule source de vérité** pour l'état est **G18** — le fil que la lampe reçoit réellement —
même quand la broche est configurée en sortie, on peut relire son niveau (`GPIO.in >> 18`).

## 2. Le protocole des boutons

Les boutons ne sont pas des contacts secs : le PCB émet une **trame de créneaux** sur un seul fil.
Les durées sont mesurées en microsecondes, **horodatées par interruption** (une boucle logicielle
préemptée par le WiFi allonge les créneaux et fabrique de faux appuis).

- une trame de garde : l'index 0 est un niveau bas, puis alternance haut = cran, bas ;
- un « **cran long** » ≈ **600 µs de niveau haut** signale une **commande** ;
- la **position** du cran dans la trame désigne le bouton : seules les positions **3 à 8** sont des
  boutons (les autres servent à la synchronisation et à la température).

## 3. La logique de la lampe (reproduite dans le composant)

| Bouton | Position | Effet |
|---|---|---|
| Champignon (🍄) | 6 | RVB : séquence préprogrammée, simple on/off |
| Triangle (🔺) | 8 | liseuse : un des deux blancs, indépendant |
| Rond (⭕) | 7 | ambiance : l'autre blanc, indépendant |
| Haut (⬆️) | 5 | luminosité +1 cran (1 à 10) |
| Bas (⬇️) | 4 | luminosité −1 cran |
| Droite (➡️) | 3 | température : chaude → jour → froide → chaude |

Règle de température mémorisée par le composant : **les deux blancs éteints**, le prochain
allumage repart en **chaud** ; **tant qu'un blanc est allumé**, la température reste où elle est.

## 4. Montage

1. Couper l'alimentation. Ouvrir la lampe, repérer le **fil `KEY`** entre le PCB des boutons et la
   carte LED.
2. Couper ce fil. Le côté **boutons** va sur **GPIO4**, le côté **carte LED** sur **GPIO18**.
3. **Masse commune obligatoire** : `GND` de l'ESP32 relié au `GND` de la lampe. Sans elle, rien ne
   fonctionne et le signal peut être mauvais.
4. Vérifier les **niveaux** : ce montage suppose un signal **3,3 V**. Mesurer au multimètre /
   à l'oscilloscope avant de brancher l'ESP32 ; si le signal est en 5 V, prévoir un niveau-shifter,
   ou au minimum une résistance série.
5. Alimenter l'ESP32 (5 V USB ou convertisseur depuis la lampe).

## 5. Compiler et flasher

```bash
cp secrets.yaml.example secrets.yaml   # puis remplir ses propres valeurs
esphome run shroommate.yaml
```

`shroommate.yaml` attend :

- `custom_component` qui instancie `ShroommateComponent` (défini dans `shroommate.h`) ;
- `logger` avec `baud_rate: 0` : le port série est **silencieux**, le flux du PCB le brouillerait ;
- `safe_mode: disabled` : les boutons physiques doivent fonctionner même sans WiFi ;
- `api.reboot_timeout: 0s`.

Le fichier `shroommate.h` utilise le framework **Arduino** (ESP-IDF sous-jacent) et des
**registres GPIO directs** plus un **RMT** : c'est spécifique à l'ESP32 « classique », pas au S3/C3.

## 6. Utilisation dans Home Assistant

Le composant publie :

- `button` × 6 — un par bouton physique (appui = même effet qu'un doigt sur la lampe) ;
- `text_sensor` : état courant et température (`chaude` / `jour` / `froide`) ;
- `binary_sensor` × 3 : liseuse, ambiance, RVB ;
- `sensor` : luminosité (1 à 10).

Les appuis faits **à la main** sur la lampe remontent aussi dans Home Assistant, puisque la
détection lit le fil que la lampe reçoit.

## 7. Pièges, dans l'ordre où ils arrivent

- **Faux appuis aléatoires** → une boucle logicielle mesure les créneaux ; il faut la capture par
  interruption (c'est le point de conception de `shroommate.h`).
- **Rien ne marche, aucun signal** → masse non commune, ou fil `KEY` coupé du mauvais côté.
- **La lampe s'allume toute seule au démarrage** → l'ESP32 sort en OUTPUT avant d'avoir lu l'état :
  laisser le relais s'installer avant d'émettre.
- **Le port série fige le flash** → `upload_speed: 115200` ; au-delà, le port USB virtuel de
  certaines VM décroche.
- **L'ESP32 redémarre sans WiFi** → laisser `safe_mode` désactivé, sinon plus aucun bouton.

## 8. Ce qui n'est pas ici

`secrets.yaml` (WiFi, clé API), les journaux de mise au point et le dossier `.esphome/` de
compilation : ils contiennent des identifiants ou sont propres à une machine. Voir `.gitignore`.

## Licence

MIT. Projet personnel, sans lien avec le fabricant de la lampe. Le protocole a été relevé sur
l'appareil, à des fins d'interopérabilité.
