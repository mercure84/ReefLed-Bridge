#!/bin/bash
# Prépare une version du pont pour la page d'installation (docs/) :
#   - compile le programme ;
#   - copie les 4 fichiers de l'installateur web dans docs/firmware/v<N>/ et met à jour manifest.json ;
#   - signe le programme (clé privée HORS du dépôt) → reeflight-pont-signed.bin, que l'app envoie au pont ;
#   - écrit docs/latest.json (version, fichier signé, MD5, taille) lu par l'app.
# Usage : tools/sign-release.sh <version>   (la version doit être celle de FIRMWARE_VERSION)
# Clé : $REEFLIGHT_SIGNING_KEY, par défaut ~/.secrets/reeflight/firmware-signing.pem (jamais dans git).
set -euo pipefail
VERSION="${1:?version attendue, ex. 8}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
KEY="${REEFLIGHT_SIGNING_KEY:-$HOME/.secrets/reeflight/firmware-signing.pem}"
CORE="$(ls -d "$HOME"/Library/Arduino15/packages/esp32/hardware/esp32/* | tail -1)"
CLI="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
SIGN="$CORE/tools/bin_signing.py"
[ -f "$KEY" ] || { echo "Clé de signature introuvable : $KEY" >&2; exit 1; }
grep -q "FIRMWARE_VERSION = \"$VERSION\"" "$ROOT/ReefLightBridge/ReefLightBridge.ino" \
  || { echo "FIRMWARE_VERSION n'est pas \"$VERSION\" dans le programme" >&2; exit 1; }

BUILD="$(mktemp -d)"
trap 'rm -rf "$BUILD"' EXIT
"$CLI" compile --fqbn esp32:esp32:esp32:PartitionScheme=min_spiffs --output-dir "$BUILD" "$ROOT/ReefLightBridge" | tail -2

OUT="$ROOT/docs/firmware/v$VERSION"
mkdir -p "$OUT"
cp "$BUILD/ReefLightBridge.ino.bin" "$OUT/reeflight-pont.bin"
cp "$BUILD/ReefLightBridge.ino.bootloader.bin" "$OUT/bootloader.bin"
cp "$BUILD/ReefLightBridge.ino.partitions.bin" "$OUT/partitions.bin"
cp "$CORE/tools/partitions/boot_app0.bin" "$OUT/boot_app0.bin"

python3 "$SIGN" --bin "$OUT/reeflight-pont.bin" --key "$KEY" --out "$OUT/reeflight-pont-signed.bin" >/dev/null
python3 "$SIGN" --extract-pubkey "$KEY" --out "$BUILD/pub.pem" >/dev/null
python3 "$SIGN" --verify "$OUT/reeflight-pont-signed.bin" --pubkey "$BUILD/pub.pem" | tail -1

sed -i '' -E "s#firmware/v[0-9]+/#firmware/v$VERSION/#g; s#\"version\": \"[0-9]+\"#\"version\": \"$VERSION\"#" "$ROOT/docs/manifest.json"
MD5=$(md5 -q "$OUT/reeflight-pont-signed.bin")
SIZE=$(stat -f%z "$OUT/reeflight-pont-signed.bin")
cat > "$ROOT/docs/latest.json" <<JSON
{
  "version": "$VERSION",
  "app": "firmware/v$VERSION/reeflight-pont-signed.bin",
  "md5": "$MD5",
  "size": $SIZE
}
JSON
echo "Version $VERSION prête dans docs/ (signée, $SIZE octets)."
