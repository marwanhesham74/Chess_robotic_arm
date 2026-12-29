#!/usr/bin/env bash
# Assemble the Java-only shell using Android SDK tools, without a Gradle daemon.
set -euo pipefail
cd "$(dirname "$0")/.."
SDK="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-}}"
BT="${BUILD_TOOLS:-$SDK/build-tools/34.0.0}"
PLAT="${ANDROID_JAR:-$SDK/platforms/android-34/android.jar}"
for file in "$BT/aapt2" "$BT/d8" "$PLAT" dist/app/index.html; do
  if [[ ! -f "$file" ]]; then echo "Missing $file" >&2; exit 1; fi
done
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
mkdir -p "$work/classes" "$work/dex" "$work/res/drawable-nodpi"
cp -r android/res/. "$work/res/"
cp assets/teamlogo.webp "$work/res/drawable-nodpi/teamlogo.webp"
"$BT/aapt2" compile --dir "$work/res" -o "$work/resources.zip"
"$BT/aapt2" link -I "$PLAT" --manifest android/AndroidManifest.xml -o "$work/unsigned.apk" -A dist/app "$work/resources.zip"
java -m jdk.compiler/com.sun.tools.javac.Main -g:none -source 8 -target 8 -bootclasspath "$PLAT:$BT/core-lambda-stubs.jar" -d "$work/classes" android/*.java
# Pin D8 for JDK 21 compatibility. An existing R8_JAR supports offline builds.
if [[ -z "${R8_JAR:-}" ]]; then
  R8_JAR="${XDG_CACHE_HOME:-$HOME/.cache}/inno-chess/r8-8.3.37.jar"
  if [[ ! -f "$R8_JAR" ]]; then
    mkdir -p "$(dirname "$R8_JAR")"
    curl -fsSL --retry 2 https://storage.googleapis.com/r8-releases/raw/8.3.37/r8.jar -o "$work/r8.jar"
    echo "900dfbc649519969fc5a4c7520d6b7355338e565fa1249874e0190b8d61b1199  $work/r8.jar" | sha256sum -c -
    cp "$work/r8.jar" "$R8_JAR"
  fi
fi
dexer=(java -cp "$R8_JAR" com.android.tools.r8.D8)
mapfile -d '' classes < <(find "$work/classes" -name "*.class" -print0)
"${dexer[@]}" --lib "$PLAT" --min-api 23 --output "$work/dex" "${classes[@]}"
(cd "$work/dex"; zip -q "$work/unsigned.apk" classes.dex)
"$BT/zipalign" -p -f 4 "$work/unsigned.apk" "$work/aligned.apk"
key="${INNO_TEST_KEY:-$HOME/.android/inno-local-debug.jks}"
if [[ ! -e "$key" ]]; then
  mkdir -p "$(dirname "$key")"
  (umask 077; keytool -genkeypair -keystore "$key" -storepass android -keypass android -alias innotest -keyalg RSA -keysize 3072 -validity 3650 -dname "CN=INNOVATRONICS Tablet Test, O=INNOVATRONICS")
fi
apk=dist/INNO_Chess_v0.8.5.apk
"$BT/apksigner" sign --ks "$key" --ks-key-alias innotest --ks-pass pass:android --key-pass pass:android --out "$apk" "$work/aligned.apk"
"$BT/apksigner" verify --min-sdk-version 23 --verbose "$apk"
"$BT/zipalign" -c -p 4 "$apk"
"$BT/aapt" dump badging "$apk" | sed -n '1,20p'
