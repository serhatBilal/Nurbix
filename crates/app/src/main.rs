// A release build on Windows is a window program: no console opens behind it. Its commands
// (convert, info, mcp, --help) reach the terminal they are run from through `console::attach`.
// A debug build keeps the console, for its messages.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

mod app;
mod approval;
mod assembly;
#[cfg(test)]
mod assembly_measure;
mod autosave;
mod batch;
mod bench;
mod callout;
mod camera;
mod card;
mod chain;
mod changes;
mod cli;
mod clip;
mod console;
mod contact;
mod controls;
mod crash;
mod derived;
mod doc;
mod dxfin;
mod element;
mod equation;
mod explode;
mod expr;
mod family;
mod fastener;
mod files;
mod film;
mod fittings;
mod flat;
mod frames;
mod gpu;
mod harness;
mod hold;
mod holding;
mod hole;
mod hosing;
mod i18n;
mod infill;
mod linkage;
mod links;
mod look;
mod lookfile;
mod macros;

mod cutting;
mod flexed;
mod job;
mod job_lean;
mod job_probe;
mod job_show;
mod job_slots;
mod job_speeds;
mod keys;
mod lathe;
mod lathe_live;
mod lathe_show;
mod lathe_speeds;
mod lathe_tools;
mod law;
mod mating;
mod mcp;
mod mcp_compare;
mod mcp_controls;
mod mcp_elements;
mod mcp_family;
mod mcp_film;
mod mcp_frames;
mod mcp_free;
mod mcp_harness;
mod mcp_hoses;
mod mcp_infill;
mod mcp_job;
mod mcp_lathe;
mod mcp_looks;
mod mcp_macro;
mod mcp_metal;
mod mcp_more;
mod mcp_motion;
mod mcp_nest;
mod mcp_own;
mod mcp_parts;
mod mcp_patterns;
mod mcp_pipes;
mod mcp_regions;
mod mcp_render;
mod mcp_scans;
mod mcp_sheets;
mod mcp_speeds;
mod mcp_steps;
mod mcp_strength;
mod mcp_team;
mod mcp_tolerances;
mod mcp_wire_cut;
mod mcp_wires;
mod mechanism;
mod model;
#[cfg(test)]
mod naming_measure;
mod nav;
mod nesting;
mod offscreen;
mod own;
mod own_image;
mod page;
mod params;
mod partfile;
mod pattern;
mod picture;
mod piping;
mod place;
mod plugins;
mod prefs;
mod printing;
mod puck;
mod regions;
mod remarks;
mod revisions;
mod rules;
mod scans;
mod seat;
mod sectionio;
mod sizes;
mod skeleton;
mod sketch;
mod sketcher;
mod steps;
mod strength;
mod studio;
mod svgin;
mod text;
mod thread;
mod through;
mod ties;
mod tooling;
mod track;
mod ui;
mod units;
mod update;
mod variant;
mod video;
mod wire_job;
mod wire_rings;
mod wire_show;

use eframe::egui;

fn main() -> eframe::Result {
    let all: Vec<String> = std::env::args().skip(1).collect();
    if all.first().is_some_and(|a| cli::is_command(a)) {
        console::attach();
    }
    // (a command keeps the default panic message; the window gets the log and crash reports)
    if !all.first().is_some_and(|a| cli::is_command(a)) {
        crash::init(true);
    }
    if let Some(code) = cli::run(&all) {
        std::process::exit(code);
    }
    let mut args = all.into_iter();
    let mut screenshot = None;
    let mut open: Vec<std::path::PathBuf> = Vec::new();
    let mut demo = None;
    let mut language = None;
    let mut size = [1360.0f32, 860.0];
    while let Some(a) = args.next() {
        match a.as_str() {
            "--lang" => language = args.next(),
            "--screenshot" => screenshot = args.next().map(std::path::PathBuf::from),
            "--demo" => demo = args.next(),
            // a theme for this run only ("light" or "dark")
            "--theme" => {
                if let Some(t) = args.next() {
                    std::env::set_var("NURBIX_THEME", t);
                }
            }
            // the window's size, "1024x700"
            "--size" => {
                if let Some((w, h)) = args.next().as_deref().and_then(|s| s.split_once('x')) {
                    if let (Ok(w), Ok(h)) = (w.parse(), h.parse()) {
                        size = [w, h];
                    }
                }
            }
            "--open" => open.extend(args.next().map(std::path::PathBuf::from)),
            other if !other.starts_with("--") => open.push(std::path::PathBuf::from(other)),
            _ => {}
        }
    }
    i18n::set_lang(i18n::startup_lang(language.as_deref()));
    units::load();
    nav::load();
    keys::load();
    puck::load();
    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        depth_buffer: 32,
        multisampling: gpu::SAMPLES as u16,
        viewport: {
            let v = egui::ViewportBuilder::default().with_app_id("nurbix");
            match ui::brand::window_icon() {
                Some(icon) => v.with_icon(icon),
                None => v,
            }
        }
        .with_title("Nurbix")
        .with_inner_size(size)
        .with_min_inner_size([800.0, 500.0]),
        ..Default::default()
    };
    let mut options = options;
    // frames timed for NURBIX_BENCH come as fast as they can, not at the screen's rate; those of
    // a screenshot do not wait for the screen either (off or busy, it could hold them for good)
    if std::env::var("NURBIX_BENCH").is_ok() || screenshot.is_some() {
        options.wgpu_options.surface.present_mode = eframe::wgpu::PresentMode::AutoNoVsync;
    }
    // our own choice of graphics adapter: a software one when there is no usable card
    if let eframe::egui_wgpu::WgpuSetup::CreateNew(setup) = &mut options.wgpu_options.wgpu_setup {
        setup.native_adapter_selector = Some(std::sync::Arc::new(gpu::choose_adapter));
        // the features for drawing many meshes with few calls, when the adapter has them
        let base = setup.device_descriptor.clone();
        setup.device_descriptor = std::sync::Arc::new(move |adapter| {
            let mut d = base(adapter);
            d.required_features |= gpu::indirect_features(adapter);
            d
        });
    }
    let result = eframe::run_native(
        "Nurbix",
        options,
        Box::new(move |cc| {
            let mut open = open.into_iter();
            puck::start(&cc.egui_ctx, screenshot.is_some());
            let first = app::NurbixApp::new(cc, screenshot, open.next(), demo);
            let mut projects = app::Projects::new(first);
            projects.open_also(open.collect());
            Ok(Box::new(projects))
        }),
    );
    if let Err(e) = &result {
        // without this the program would end without a word (on Windows it has no console)
        log::error!("the window could not be opened: {e}");
        let _ = rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Error)
            .set_title("Nurbix")
            .set_description(i18n::tf!(
                "Nurbix could not start its graphics: {}\n\nUpdating the graphics driver usually helps. On a virtual machine or over remote desktop, start Nurbix with the environment variable NURBIX_SOFTWARE_GPU=1.",
                e.to_string()
            ))
            .set_buttons(rfd::MessageButtons::Ok)
            .show();
    }
    result
}
