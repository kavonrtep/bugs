# bugs

Realistic critters crawling over the open windows on sway: a click-through
wlr-layer-shell overlay, drawn with OpenGL ES 3. Rust, edition 2024.
Public repo: https://github.com/kavonrtep/bugs (MIT). `README.md` has the usage
and a list of what each source file does.

## Build and check

    cargo fmt
    cargo build --release
    cargo test --release        # simulation tests, a few seconds
    cargo test --release -- --nocapture   # also prints the measured numbers

- Building needs `libwayland-dev libegl-dev`.
- The tests do not compile the shaders. After changing `shader.vert` or
  `shader.frag`, run the program too.
- Look at visual changes in a separate headless sway (`WLR_BACKENDS=headless`,
  screenshots with `grim`), not on the user's desktop. Don't kill a `bugs`
  process you didn't start.
- Stills don't show whether movement looks right; ask the user to judge it.
- Useful for a quick look: `--warm 30` (seconds simulated before the start) and
  `--battery 100 --battery-fps 0` (no savings on battery).

## Behaviour to keep

- Clicks and keys always pass through to the windows below.
- Ants, spiders, cockroaches and centipedes are seen from above. The inchworm is
  seen from the side, so it only walks on edges of windows and screens. It goes
  round corners and crosses to other edges within reach (`find_hop` and `cross`
  in `worm.rs`; tested by `inchworms_get_around`).
- A walking inchworm lies flat, `_______`, then lifts only its middle, `__/\__`
  (`GATHERED` and `FLAT` in `worm.rs`).
- A walking centipede shows about two waves along its body at any speed. The
  sway depends on distance, not time, and the joints follow the head's exact
  path (`WAVES` and `SWAY` in `sim.rs`, `chain.rs`).
- A fly stays on the ground for a few seconds (dashes, turns, cleaning), then
  takes off and mostly leaves the screen; it comes back later. In the air it
  flies straight and turns suddenly, grows with height, and its shadow moves
  away (`fly.rs`; tested by `flies_come_walk_and_leave`).
- Bodies must not overlap (`collide.rs`; tested by `bodies_stay_apart`).
- On battery: fewer critters and 30 fps.

## Releasing

`.github/workflows/release.yml` runs when a release is published (not for
drafts). It tests, builds and attaches `bugs-<tag>-x86_64-linux.tar.gz` and its
checksum to the release, in a minute or two.

1. Raise `version` in `Cargo.toml`.
2. Run `cargo build --release`, which also updates `Cargo.lock`. The workflow
   builds with `--locked` and fails if the lock file is out of date.
3. Commit and push both files.
4. `gh release create vX.Y.Z --title "bugs X.Y.Z" --generate-notes`
5. Check that the run passed and that both files are on the release page.

- Publish a release only when the user asks for it.
- To test the workflow without a release: `gh workflow run release.yml`. The
  archive is then kept with the run for 7 days.
- If a build fails, the release stays up without a binary; re-run it from the
  Actions tab.
- The runner is `ubuntu-22.04` on purpose: the binary needs the glibc it was
  built with or newer (2.35 there). A newer runner drops older distributions.
