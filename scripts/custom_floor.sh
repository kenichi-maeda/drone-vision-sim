#!/bin/bash
# Custom floor photo for the Duckiematrix web renderer.
#   bash scripts/custom_floor.sh build <photo> <width_m> <height_m> <name>   # make a floor
#   bash scripts/custom_floor.sh serve [port]                                # serve the renderer (default 8095)
# Open the renderer with &floor=<name> for that floor; leave it out for the normal grass.
set -euo pipefail
# The newest web renderer dts has downloaded (dts matrix run once with the web renderer if there is none).
REL=${DUCKIEMATRIX_WEB:-$(ls -d "$HOME"/.duckietown/duckiematrix/releases/*-webgl/duckiematrix 2>/dev/null | sort -V | tail -1)}
[ -n "$REL" ] && [ -f "$REL/index.html" ] || { echo "no Duckiematrix web renderer found; set DUCKIEMATRIX_WEB"; exit 1; }
WEB=${CUSTOM_FLOOR_DIR:-$HOME/.duckietown/custom_floor}/web
IMAGE=${CUSTOM_FLOOR_IMAGE:-duckietown/dt-duckiematrix:ente-arm64v8}
HERE=$(cd "$(dirname "$0")" && pwd)

setup_web() {
  mkdir -p "$WEB/Build/floors"
  for f in "$REL"/*; do
    case $(basename "$f") in index.html|ServiceWorker.js|Build) ;; *) ln -sfn "$f" "$WEB/$(basename "$f")" ;; esac
  done
  for f in "$REL"/Build/*; do ln -sfn "$f" "$WEB/Build/$(basename "$f")"; done
  # ?floor=<name> loads Build/floors/<name>.data instead of the stock data.
  sed 's#dataUrl: buildUrl + "/duckiematrix.data",#dataUrl: buildUrl + (f => f ? "/floors/" + f.replace(/[^A-Za-z0-9_-]/g, "") + ".data" : "/duckiematrix.data")(new URLSearchParams(location.search).get("floor")),#' \
    "$REL/index.html" > "$WEB/index.html"
  grep -q '/floors/' "$WEB/index.html" || { echo "could not patch index.html (renderer version changed?)"; exit 1; }
  # The stock service worker caches the data file forever, so a new floor would never load.
  cat > "$WEB/ServiceWorker.js" <<'JS'
self.addEventListener('install', e => self.skipWaiting());
self.addEventListener('activate', e => e.waitUntil(caches.keys().then(ks => Promise.all(ks.map(k => caches.delete(k)))).then(() => self.clients.claim())));
self.addEventListener('fetch', e => e.respondWith(fetch(e.request, {cache: 'no-store'})));
JS
}

case ${1:-} in
  build)
    [ $# -eq 5 ] || { echo "usage: $0 build <photo> <width_m> <height_m> <name>"; exit 1; }
    setup_web
    photo=$(realpath "$2"); lib=$(dirname "$WEB")/pylib
    mkdir -p "$lib"
    docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$lib":/pylib -v "$REL/Build":/orig:ro -v "$photo":/photo:ro \
      -v "$WEB/Build/floors":/out -v "$HERE":/scripts:ro -e PYTHONPATH=/pylib --entrypoint bash "$IMAGE" -c "
        python3 -c 'import UnityPy, PIL' 2>/dev/null || pip install -q --target /pylib UnityPy==1.25.4 >/dev/null
        python3 /scripts/custom_floor.py /orig/duckiematrix.data /photo $3 $4 /out/$5.data"
    echo "open the renderer with &floor=$5" ;;
  serve)
    setup_web
    echo "serving $WEB on port ${2:-8095}"
    exec python3 -c '
import functools, http.server, sys
class H(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control", "no-store"); super().end_headers()
http.server.ThreadingHTTPServer(("0.0.0.0", int(sys.argv[2])), functools.partial(H, directory=sys.argv[1])).serve_forever()
' "$WEB" "${2:-8095}" ;;
  *) sed -n 2,5p "$0"; exit 1 ;;
esac
