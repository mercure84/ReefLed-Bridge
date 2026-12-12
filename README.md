# Pont ReefLight · page d'installation

Page web qui installe le programme du pont Wi-Fi ReefLight sur un ESP32 classique (ESP32-WROOM-32),
depuis Chrome ou Edge, sans Arduino. Elle utilise [ESP Web Tools](https://esphome.github.io/esp-web-tools/).

**Page en ligne :** https://mercure84.github.io/ReefLed-Bridge/

## Contenu

- `docs/index.html` : la page (français / anglais).
- `docs/manifest.json` : ce que le bouton installe (carte ESP32, fichiers et adresses en mémoire flash).
- `docs/firmware/vN/` : le programme compilé (Arduino, paquet esp32 3.3.12, carte « ESP32 Dev Module »,
  partitions « Minimal SPIFFS »). Le chargeur de démarrage, la table des partitions et `boot_app0`
  sont écrits séparément du programme, pour qu'une mise à jour sans effacement garde le Wi-Fi et la rampe.

## Publier une nouvelle version

1. Compiler le pont avec « Exporter le binaire compilé » (ou `arduino-cli compile -e`).
2. Copier les 4 fichiers `.bin` dans `docs/firmware/vN/` (noms comme dans `manifest.json`).
3. Mettre à jour `version` et les chemins dans `manifest.json`, et le numéro sur le bouton de `index.html`.

Projet personnel, gratuit et non officiel, sans lien avec le fabricant de la rampe.

Le programme source du pont est dans `ReefLightBridge/ReefLightBridge.ino`.
