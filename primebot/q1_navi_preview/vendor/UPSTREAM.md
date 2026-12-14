# Vendored navigation sources

- Upstream repository: `https://github.com/4paradigm/phanthymotus`
- Pinned revision: `fff8bdbb9a3d3cf832d2cf37f35d50f21385c806`
- Upstream source root: `actucore/plugins`
- Vendored paths: `navi/` and `control_stream/`
- License: Apache-2.0; see [`LICENSE`](LICENSE).

The local `navi/plugin.py` declares the canvas lifecycle parameters in its
tool schema and lets `preview.py` override `COMMAND_SOURCE` so Q1 does not
share a control-stream identity with ActuCore.

## Updating the snapshot

1. Select and record an exact upstream commit; do not update from a moving branch or tag.
2. Compare that commit's `actucore/plugins/navi` and
   `actucore/plugins/control_stream` trees with the vendored directories here.
3. Copy the reviewed upstream changes into those two directories and preserve the
   upstream license and notices.
4. Keep Q1-specific topic adaptation and the `motus.control/1` output wrapper in
   `primebot/q1_navi_preview/preview.py`; do not fold those changes into upstream
   files without documenting the local patch.
5. Update the pinned revision above and the source reference in
   `primebot/q1_navi_preview/README.md`, then review the resulting diff and run the
   navigation preview tests before publishing.
