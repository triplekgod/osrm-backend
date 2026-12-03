#!/usr/bin/env bash
set -Eeuo pipefail

# Container-local settings; do not change Git configuration on the Astra host.
git config --global http.version HTTP/1.1
baseline="$(python3 -c 'import json; print(json.load(open("/src/vcpkg-configuration.json"))["default-registry"]["baseline"])')"
if [[ ! "$baseline" =~ ^[0-9a-f]{40}$ ]]; then
    echo '[DEPENDENCIES] Invalid registry commit' >&2
    exit 1
fi
echo "[DEPENDENCIES] Downloading registry snapshot $baseline (no Git fetch)"
curl --http1.1 --fail --location --retry 5 --retry-all-errors --retry-delay 10 \
    --connect-timeout 30 --output /tmp/native-registry.tar.gz \
    "https://codeload.github.com/microsoft/vcpkg/tar.gz/$baseline"
mkdir -p /vcpkg-registry
tar -xzf /tmp/native-registry.tar.gz --strip-components=1 -C /vcpkg-registry
python3 /usr/local/bin/create-native-registry.py /vcpkg-registry /src
cp /src/vcpkg-configuration.json /vcpkg-local-configuration.json
export VCPKG_DEFAULT_BINARY_CACHE=/root/.cache/vcpkg/archives
mkdir -p /src/build/vcpkg_installed "$VCPKG_DEFAULT_BINARY_CACHE"
case "${1:-amd64}" in
    amd64) triplet=x64-linux ;;
    arm64) triplet=arm64-linux ;;
    *) echo "Unsupported TARGETARCH: $1" >&2; exit 1 ;;
esac
echo "[DEPENDENCIES] Triplet: $triplet; Git transport: HTTP/1.1"

for attempt in 1 2 3 4; do
    echo "[DEPENDENCIES] Installation attempt $attempt/4"
    status=0
    "${VCPKG_ROOT}/vcpkg" install \
        --x-manifest-root=/src \
        --x-install-root=/src/build/vcpkg_installed \
        --triplet="$triplet" \
        --no-print-usage \
        --clean-buildtrees-after-build \
        --clean-packages-after-build 2>&1 | tee /tmp/native-dependencies.log || status=$?
    if (( status == 0 )); then
        exit 0
    fi
    if (( attempt == 4 )) || ! grep -Eiq \
        'RPC failed|early EOF|unexpected disconnect|Could not resolve|Could not connect|Failed to connect|Connection (reset|timed out)|SSL_ERROR|TLS (connection|connect)|curl: \((5|6|7|18|28|35|52|55|56|92)\)|HTTP[^[:space:]]* (429|500|502|503|504)' \
        /tmp/native-dependencies.log; then
        echo "[DEPENDENCIES] Installation failed (exit $status); see log above" >&2
        exit "$status"
    fi
    echo "[DEPENDENCIES] Network failure; retrying in $((attempt * 10)) seconds"
    sleep "$((attempt * 10))"
done
