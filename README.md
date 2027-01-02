# bugs

Realistic ants, cockroaches, centipedes, inchworms, flies and spiders crawling over your open windows on sway (or any
compositor with wlr-layer-shell). Clicks and keys pass through to your windows.

![Ants, cockroaches, centipedes, inchworms and a spider crawling over three open windows](docs/bugs.gif)

Download a binary for 64-bit x86 Linux from the
[releases](https://github.com/kavonrtep/bugs/releases), unpack it and run `./bugs`.
Or build it yourself; this needs Rust and the development files of Wayland and EGL
(`libwayland-dev libegl-dev` on Debian and Ubuntu):

    cargo build --release
    ./target/release/bugs --ants 60 --roaches 3 --spiders 2 --scale 1.2
    pkill -x bugs          # stop

`bugs --help` lists all options.

On battery only 40% of the critters stay out; the rest walk off and come back
when you plug in. Change it with `--battery PCT` (100 keeps them all).
The frame rate also drops to 30 fps on battery; see `--battery-fps`.
Use `--saver` to get this behaviour on mains power too.

## Windows

On sway the bugs know where your windows are. Ants run their trails along window
borders, and cockroaches and centipedes slip under windows and peek out again. Close a window
with one underneath and it runs. This needs `SWAYSOCK`, which sway sets.

Inchworms are seen from the side, so they walk on edges only: around windows and
along the screen's border. They go round corners and reach over to other edges
close by. Close the window under one and it falls off.

Flies drop in, walk about for a few seconds, clean themselves and fly off; later
they come back. They also take off when something comes too close, or when the
window under them moves or closes.

Spiders hunt the ants: they stalk, pounce and carry the catch off the screen.

If the bugs are hard to see on dark windows, raise `--edge` (default 40).

## As a screensaver

Copy the binary somewhere in your PATH, e.g. `~/.local/bin/`, and add to
`~/.config/sway/config` (bugs after 5 idle minutes, gone when you return):

    exec swayidle timeout 300 "$HOME/.local/bin/bugs" resume 'pkill -x bugs'

They are not visible over swaylock; a lock screen hides everything else.

## Source

- `sim.rs` behaviour: trails, foraging, pauses, fear of spiders
- `power.rs` battery detection
- `windows.rs` window positions from sway
- `collide.rs` keeps bodies from overlapping
- `gait.rs` foot placement
- `chain.rs`, `worm.rs` bodies of the centipede and the inchworm
- `fly.rs` the fly, on the ground and in the air
- `anatomy.rs` body shapes, colours and leg joints
- `shader.frag` surface detail, light, hairs and shadows
- `render.rs`, `main.rs` OpenGL and Wayland

## Licence

MIT, see [LICENSE](LICENSE).
