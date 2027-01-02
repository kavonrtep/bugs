mod anatomy;
mod chain;
mod collide;
mod fly;
mod gait;
mod math;
mod power;
mod render;
mod sim;
mod windows;
mod worm;

use std::ffi::c_void;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use khronos_egl as egl;
use rustix::event::{PollFd, PollFlags, Timespec, poll};
use smithay_client_toolkit::{
    compositor::{CompositorHandler, CompositorState, FrameCallbackData, Region},
    delegate_registry,
    output::{OutputHandler, OutputState},
    registry::{ProvidesRegistryState, RegistryState},
    registry_handlers,
    shell::{
        WaylandSurface,
        wlr_layer::{
            Anchor, KeyboardInteractivity, Layer, LayerShell, LayerShellHandler, LayerSurface,
            LayerSurfaceConfigure,
        },
    },
};
use wayland_client::{
    Connection, Proxy, QueueHandle,
    backend::WaylandError,
    globals::registry_queue_init,
    protocol::{wl_output, wl_surface},
};
use wayland_egl::WlEglSurface;

use render::Renderer;
use sim::{Config, Rect, Window, World};

const HELP: &str = "\
bugs - ants, cockroaches, centipedes, inchworms, flies and spiders crawling over your sway desktop

Usage: bugs [options]
  --ants N       number of ants (default 40)
  --roaches N    number of cockroaches (default 2)
  --centipedes N  number of centipedes (default 1)
  --worms N      number of inchworms (default 1)
  --flies N      number of flies (default 2)
  --spiders N    number of spiders (default 1)
  --scale X      critter size multiplier (default 1.0)
  --edge PCT     strength of the light outline that makes them stand out on
                 dark windows (default 40, 0 = off)
  --warm SECS    simulate this long first, so they are already there
  --battery PCT  share of critters kept on battery power (default 40);
                 100 keeps them all
  --battery-fps N  frame rate limit on battery (default 30, 0 = no limit)
  --saver        always behave as if on battery
  -h, --help     show this help

Clicks and keys pass through to your windows. Stop it with: pkill -x bugs";

type Error = Box<dyn std::error::Error>;

struct Gl {
    egl: egl::Instance<egl::Static>,
    display: egl::Display,
    config: egl::Config,
    context: egl::Context,
    /// Created with the first surface, as it needs a current context.
    renderer: Option<Renderer>,
}

impl Gl {
    fn new(conn: &Connection) -> Result<Gl, Error> {
        let egl = egl::Instance::new(egl::Static);
        let native = conn.backend().display_ptr() as *mut c_void;
        // SAFETY: the pointer belongs to `conn`, which outlives the app state.
        let display = unsafe { egl.get_display(native) }.ok_or("no EGL display")?;
        egl.initialize(display)?;
        egl.bind_api(egl::OPENGL_ES_API)?;
        #[rustfmt::skip]
        let attrs = [
            egl::SURFACE_TYPE, egl::WINDOW_BIT,
            egl::RENDERABLE_TYPE, egl::OPENGL_ES3_BIT,
            egl::RED_SIZE, 8, egl::GREEN_SIZE, 8, egl::BLUE_SIZE, 8, egl::ALPHA_SIZE, 8,
            egl::NONE,
        ];
        let config = egl
            .choose_first_config(display, &attrs)?
            .ok_or("no EGL config with transparency")?;
        let ctx_attrs = [egl::CONTEXT_CLIENT_VERSION, 3, egl::NONE];
        let context = egl.create_context(display, config, None, &ctx_attrs)?;
        Ok(Gl {
            egl,
            display,
            config,
            context,
            renderer: None,
        })
    }
}

/// The overlay on one monitor.
struct Screen {
    output: wl_output::WlOutput,
    layer: LayerSurface,
    rect: Rect,
    scale: i32,
    /// Present once the compositor has told us the size.
    target: Option<(egl::Surface, WlEglSurface)>,
    /// When to draw a frame that was held back to save power.
    due: Option<Instant>,
    /// Time slot of the last frame, for even pacing under a limit.
    slot: Instant,
}

struct App {
    registry: RegistryState,
    outputs: OutputState,
    compositor: CompositorState,
    layer_shell: LayerShell,
    gl: Gl,
    screens: Vec<Screen>,
    world: World,
    last_step: Instant,
    warm: f32,
    on_battery: Arc<AtomicBool>,
    battery_share: f32,
    battery_fps: f32,
    edge: f32,
    windows: Receiver<Vec<Window>>,
    prims: Vec<anatomy::Prim>,
    error: Option<Error>,
}

impl App {
    fn add_screen(&mut self, qh: &QueueHandle<Self>, output: wl_output::WlOutput) {
        let surface = self.compositor.create_surface(qh);
        // An empty input region lets every click through.
        match Region::new(&self.compositor) {
            Ok(region) => surface.set_input_region(Some(region.wl_region())),
            Err(e) => {
                // Without it the overlay would swallow all input.
                self.error = Some(e.into());
                return;
            }
        }
        let layer = self.layer_shell.create_layer_surface(
            qh,
            surface,
            Layer::Overlay,
            Some("bugs"),
            Some(&output),
        );
        layer.set_anchor(Anchor::all());
        layer.set_exclusive_zone(-1);
        layer.set_keyboard_interactivity(KeyboardInteractivity::None);
        layer.commit();
        let scale = self
            .outputs
            .info(&output)
            .map_or(1, |i| i.scale_factor.max(1));
        let rect = Rect {
            x: 0.0,
            y: 0.0,
            w: 0.0,
            h: 0.0,
        };
        self.screens.push(Screen {
            output,
            layer,
            rect,
            scale,
            target: None,
            due: None,
            slot: Instant::now(),
        });
    }

    /// Refreshes monitor positions and tells the simulation about them.
    fn update_layout(&mut self) {
        for s in &mut self.screens {
            if let Some((x, y)) = self
                .outputs
                .info(&s.output)
                .and_then(|i| i.logical_position)
            {
                s.rect.x = x as f32;
                s.rect.y = y as f32;
            }
        }
        let rects = self
            .screens
            .iter()
            .filter(|s| s.target.is_some())
            .map(|s| s.rect);
        self.world.set_screens(rects.collect());
    }

    fn remove_screen(&mut self, index: usize) {
        let screen = self.screens.remove(index);
        if let Some((surface, window)) = screen.target {
            let _ = self.gl.egl.make_current(self.gl.display, None, None, None);
            let _ = self.gl.egl.destroy_surface(self.gl.display, surface);
            drop(window);
        }
        self.update_layout();
    }

    fn configure(&mut self, index: usize, w: u32, h: u32) -> Result<(), Error> {
        let s = &mut self.screens[index];
        if w > 0 && h > 0 {
            s.rect.w = w as f32;
            s.rect.h = h as f32;
        }
        let (bw, bh) = (s.rect.w as i32 * s.scale, s.rect.h as i32 * s.scale);
        if bw == 0 || bh == 0 {
            return Ok(());
        }
        s.layer.wl_surface().set_buffer_scale(s.scale);
        if let Some((_, window)) = &s.target {
            window.resize(bw, bh, 0, 0);
        } else {
            let gl = &mut self.gl;
            let window = WlEglSurface::new(s.layer.wl_surface().id(), bw, bh)?;
            // SAFETY: `window` is stored next to the EGL surface and dropped after it.
            let surface = unsafe {
                gl.egl.create_window_surface(
                    gl.display,
                    gl.config,
                    window.ptr() as egl::NativeWindowType,
                    None,
                )?
            };
            gl.egl
                .make_current(gl.display, Some(surface), Some(surface), Some(gl.context))?;
            // Frame callbacks do the pacing; never block in swap.
            gl.egl.swap_interval(gl.display, 0)?;
            if gl.renderer.is_none() {
                // SAFETY: a context is current and EGL resolves its functions.
                let ctx = unsafe {
                    glow::Context::from_loader_function(|name| {
                        gl.egl
                            .get_proc_address(name)
                            .map_or(std::ptr::null(), |f| f as *const _)
                    })
                };
                gl.renderer = Some(Renderer::new(ctx)?);
            }
            s.target = Some((surface, window));
        }
        self.update_layout();
        Ok(())
    }

    fn step_world(&mut self) {
        let saving = self.on_battery.load(Ordering::Relaxed);
        self.world
            .set_activity(if saving { self.battery_share } else { 1.0 });
        if let Some(windows) = self.windows.try_iter().last() {
            self.world.set_windows(windows);
        }
        // Wait for every monitor, or the bugs would all start on the first one.
        if self.warm > 0.0 && self.screens.iter().all(|s| s.target.is_some()) {
            for _ in 0..(self.warm * 60.0) as u32 {
                self.world.step(1.0 / 60.0);
            }
            self.warm = 0.0;
            self.last_step = Instant::now();
        }
        // Every monitor's frame moves the shared world on by the real time
        // elapsed. After a long gap (screen off) the bugs simply carry on.
        let dt = self.last_step.elapsed().as_secs_f32();
        if dt < 0.002 {
            return;
        }
        self.last_step = Instant::now();
        let dt = dt.min(0.1);
        let steps = (dt / 0.017).ceil().max(1.0);
        for _ in 0..steps as u32 {
            self.world.step(dt / steps);
        }
    }

    fn draw(&mut self, qh: &QueueHandle<Self>, index: usize) -> Result<(), Error> {
        self.step_world();
        let s = &self.screens[index];
        let (Some((surface, _)), Some(renderer)) = (&s.target, &self.gl.renderer) else {
            return Ok(());
        };
        self.prims.clear();
        for ant in self.world.ants.iter().filter(|a| a.visible()) {
            anatomy::draw_ant(ant, &mut self.prims);
        }
        for worm in self.world.worms.iter().filter(|w| w.visible()) {
            anatomy::draw_worm(worm, &mut self.prims);
        }
        for fly in self.world.flies.iter().filter(|f| f.grounded()) {
            anatomy::draw_fly(fly, &mut self.prims);
        }
        for runner in self.world.runners.iter().filter(|r| r.visible()) {
            anatomy::draw_runner(runner, &mut self.prims);
        }
        for spider in self.world.spiders.iter().filter(|s| s.visible()) {
            anatomy::draw_spider(spider, &mut self.prims);
        }
        // In the air they are above all the others.
        for fly in self.world.flies.iter().filter(|f| f.flying()) {
            anatomy::draw_fly(fly, &mut self.prims);
        }
        let gl = &self.gl;
        gl.egl
            .make_current(gl.display, Some(*surface), Some(*surface), Some(gl.context))?;
        renderer.draw(s.rect, s.scale, self.edge, &self.prims);
        let wl = s.layer.wl_surface();
        wl.frame(qh, FrameCallbackData(wl.clone()));
        gl.egl.swap_buffers(gl.display, *surface)?;
        Ok(())
    }

    /// Time between frames when limited: a whole number of refreshes, so the
    /// motion stays even. None if every refresh should be drawn.
    fn frame_interval(&self, index: usize) -> Option<Duration> {
        if self.battery_fps <= 0.0 || !self.on_battery.load(Ordering::Relaxed) {
            return None;
        }
        let refresh = self
            .outputs
            .info(&self.screens[index].output)
            .and_then(|i| i.modes.iter().find(|m| m.current).map(|m| m.refresh_rate))
            .filter(|&r| r > 0)
            .map_or(60.0, |r| r as f32 / 1000.0);
        let refreshes = (refresh / self.battery_fps).round();
        (refreshes >= 2.0).then(|| Duration::from_secs_f32(refreshes / refresh))
    }

    /// Books the next frame. The slots follow a fixed clock instead of the
    /// frame callbacks: on an idle output sway sends those right after
    /// drawing, not at the next refresh.
    fn schedule(&mut self, index: usize, interval: Duration) {
        let now = Instant::now();
        let s = &mut self.screens[index];
        s.slot += interval;
        if s.slot + interval < now {
            s.slot = now; // Far behind, e.g. the screen was off.
        }
        s.due = Some(s.slot);
    }

    fn draw_due(&mut self, qh: &QueueHandle<Self>) {
        for i in 0..self.screens.len() {
            if self.screens[i].due.is_some_and(|t| t <= Instant::now()) {
                self.screens[i].due = None;
                let result = self.draw(qh, i);
                self.check(result);
            }
        }
    }

    fn find(&self, surface: &wl_surface::WlSurface) -> Option<usize> {
        self.screens
            .iter()
            .position(|s| s.layer.wl_surface() == surface)
    }

    fn check(&mut self, result: Result<(), Error>) {
        if let Err(e) = result {
            self.error = Some(e);
        }
    }
}

impl CompositorHandler for App {
    fn scale_factor_changed(
        &mut self,
        _: &Connection,
        _: &QueueHandle<Self>,
        surface: &wl_surface::WlSurface,
        factor: i32,
    ) {
        if let Some(i) = self.find(surface) {
            self.screens[i].scale = factor.max(1);
            if self.screens[i].target.is_some() {
                let result = self.configure(i, 0, 0);
                self.check(result);
            }
        }
    }

    fn transform_changed(
        &mut self,
        _: &Connection,
        _: &QueueHandle<Self>,
        _: &wl_surface::WlSurface,
        _: wl_output::Transform,
    ) {
    }

    fn frame(
        &mut self,
        _: &Connection,
        qh: &QueueHandle<Self>,
        surface: &wl_surface::WlSurface,
        _: u32,
    ) {
        let Some(i) = self.find(surface) else { return };
        if let Some(interval) = self.frame_interval(i) {
            self.schedule(i, interval);
            return;
        }
        self.screens[i].slot = Instant::now();
        let result = self.draw(qh, i);
        self.check(result);
    }

    fn surface_enter(
        &mut self,
        _: &Connection,
        _: &QueueHandle<Self>,
        _: &wl_surface::WlSurface,
        _: &wl_output::WlOutput,
    ) {
    }

    fn surface_leave(
        &mut self,
        _: &Connection,
        _: &QueueHandle<Self>,
        _: &wl_surface::WlSurface,
        _: &wl_output::WlOutput,
    ) {
    }
}

impl OutputHandler for App {
    fn output_state(&mut self) -> &mut OutputState {
        &mut self.outputs
    }

    fn new_output(&mut self, _: &Connection, qh: &QueueHandle<Self>, output: wl_output::WlOutput) {
        self.add_screen(qh, output);
    }

    fn update_output(&mut self, _: &Connection, _: &QueueHandle<Self>, _: wl_output::WlOutput) {
        self.update_layout();
    }

    fn output_destroyed(
        &mut self,
        _: &Connection,
        _: &QueueHandle<Self>,
        output: wl_output::WlOutput,
    ) {
        if let Some(i) = self.screens.iter().position(|s| s.output == output) {
            self.remove_screen(i);
        }
    }
}

impl LayerShellHandler for App {
    fn closed(&mut self, _: &Connection, _: &QueueHandle<Self>, layer: &LayerSurface) {
        if let Some(i) = self.find(layer.wl_surface()) {
            self.remove_screen(i);
        }
    }

    fn configure(
        &mut self,
        _: &Connection,
        qh: &QueueHandle<Self>,
        layer: &LayerSurface,
        configure: LayerSurfaceConfigure,
        _: u32,
    ) {
        let Some(i) = self.find(layer.wl_surface()) else {
            return;
        };
        let first = self.screens[i].target.is_none();
        let (w, h) = configure.new_size;
        let mut result = App::configure(self, i, w, h);
        // Later frames are driven by frame callbacks.
        if result.is_ok() && first {
            result = self.draw(qh, i);
        }
        self.check(result);
    }
}

impl ProvidesRegistryState for App {
    fn registry(&mut self) -> &mut RegistryState {
        &mut self.registry
    }
    registry_handlers![OutputState];
}

delegate_registry!(App);
smithay_client_toolkit::delegate_dispatch2!(App);

const OPTIONS: [&str; 11] = [
    "--ants",
    "--roaches",
    "--centipedes",
    "--worms",
    "--flies",
    "--spiders",
    "--scale",
    "--edge",
    "--warm",
    "--battery",
    "--battery-fps",
];

fn parse_args() -> Result<Config, String> {
    let mut cfg = Config {
        ants: 40,
        roaches: 2,
        centipedes: 1,
        worms: 1,
        flies: 2,
        spiders: 1,
        scale: 1.0,
        warm: 0.0,
        battery: 0.4,
        battery_fps: 30.0,
        saver: false,
        edge: 0.4,
    };
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        if arg == "-h" || arg == "--help" {
            println!("{HELP}");
            std::process::exit(0);
        }
        if arg == "--saver" {
            cfg.saver = true;
            continue;
        }
        if !OPTIONS.contains(&arg.as_str()) {
            return Err(format!("unknown option {arg}, try --help"));
        }
        let value = args.next().ok_or(format!("{arg} needs a value"))?;
        let number: f32 = value
            .parse()
            .map_err(|_| format!("{arg}: '{value}' is not a number"))?;
        let set = |max: f32| {
            if (0.0..=max).contains(&number) {
                Ok(number)
            } else {
                Err(format!("{arg} must be between 0 and {max}"))
            }
        };
        match arg.as_str() {
            "--ants" => cfg.ants = set(1000.0)? as usize,
            "--centipedes" => cfg.centipedes = set(100.0)? as usize,
            "--worms" => cfg.worms = set(100.0)? as usize,
            "--flies" => cfg.flies = set(100.0)? as usize,
            "--roaches" => cfg.roaches = set(100.0)? as usize,
            "--spiders" => cfg.spiders = set(100.0)? as usize,
            "--scale" => cfg.scale = set(20.0)?.max(0.2),
            "--battery" => cfg.battery = set(100.0)? / 100.0,
            "--edge" => cfg.edge = set(100.0)? / 100.0,
            "--battery-fps" => cfg.battery_fps = set(1000.0)?,
            _ => cfg.warm = set(600.0)?,
        }
    }
    Ok(cfg)
}

fn run(cfg: Config) -> Result<(), Error> {
    let conn = Connection::connect_to_env()?;
    let (globals, mut queue) = registry_queue_init(&conn)?;
    let qh = queue.handle();
    let seed = SystemTime::now().duration_since(UNIX_EPOCH)?.as_nanos() as u64;
    let (first_windows, windows) = windows::watch();
    let mut app = App {
        registry: RegistryState::new(&globals),
        outputs: OutputState::new(&globals, &qh),
        compositor: CompositorState::bind(&globals, &qh)?,
        layer_shell: LayerShell::bind(&globals, &qh)
            .map_err(|_| "this compositor has no layer-shell support")?,
        gl: Gl::new(&conn)?,
        screens: vec![],
        world: World::new(&cfg, seed),
        last_step: Instant::now(),
        warm: cfg.warm,
        on_battery: if cfg.saver {
            Arc::new(true.into())
        } else {
            power::watch()
        },
        battery_share: cfg.battery,
        battery_fps: cfg.battery_fps,
        edge: cfg.edge,
        windows,
        prims: vec![],
        error: None,
    };
    app.world.set_windows(first_windows);
    loop {
        queue.dispatch_pending(&mut app)?;
        app.draw_due(&qh);
        if let Some(e) = app.error.take() {
            return Err(e);
        }
        queue.flush()?;
        // None means new events are already queued.
        let Some(guard) = queue.prepare_read() else {
            continue;
        };
        let timeout = app.screens.iter().filter_map(|s| s.due).min().map(|t| {
            let left = t.saturating_duration_since(Instant::now());
            Timespec {
                tv_sec: left.as_secs() as _,
                tv_nsec: left.subsec_nanos() as _,
            }
        });
        let ready = {
            let fd = guard.connection_fd();
            match poll(&mut [PollFd::new(&fd, PollFlags::IN)], timeout.as_ref()) {
                Ok(n) => n > 0,
                Err(rustix::io::Errno::INTR) => false,
                Err(e) => return Err(e.into()),
            }
        };
        if ready {
            match guard.read() {
                Err(WaylandError::Io(e)) if e.kind() == std::io::ErrorKind::WouldBlock => {}
                other => {
                    other?;
                }
            }
        }
    }
}

fn main() {
    if let Err(e) = parse_args().map_err(Error::from).and_then(run) {
        eprintln!("bugs: {e}");
        std::process::exit(1);
    }
}
