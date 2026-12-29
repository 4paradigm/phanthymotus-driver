#!/usr/bin/env bash
# Generate one isolated pair on the operator workstation; never bake keys into an image.
set -eu
umask 077
mkdir "$1"
cd "$1"
trap 'rm -f ca.key jetson.csr nuc.csr jetson.ext nuc.ext ca.srl' EXIT
openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:P-256 -nodes -days 365 \
  -keyout ca.key -out ca.crt -subj /CN=adam-experiment -addext basicConstraints=critical,CA:TRUE
for side in nuc jetson; do
  mkdir "$side"
  cp ca.crt "$side/"
  openssl req -new -newkey ec -pkeyopt ec_paramgen_curve:P-256 -nodes \
    -keyout "$side/$side.key" -out "$side.csr" -subj "/CN=adam-$side"
  purpose=clientAuth
  if [[ "$side" == nuc ]]; then purpose=serverAuth; fi
  printf 'basicConstraints=critical,CA:FALSE\nextendedKeyUsage=%s\nsubjectAltName=DNS:adam-%s\n' "$purpose" "$side" > "$side.ext"
  openssl x509 -req -in "$side.csr" -CA ca.crt -CAkey ca.key -CAcreateserial -days 365 \
    -extfile "$side.ext" -out "$side/$side.crt"
done
