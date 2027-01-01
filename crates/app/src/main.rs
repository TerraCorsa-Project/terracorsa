// SPDX-License-Identifier: AGPL-3.0-or-later

// On Windows a release build is a GUI app: no console window behind it. Debug
// builds keep the console so the server's output stays visible while developing.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

use std::sync::Arc;
use tao::dpi::LogicalSize;
use tao::event::{Event, WindowEvent};
use tao::event_loop::{ControlFlow, EventLoopBuilder};
use tao::window::WindowBuilder;
use terracorsa_app::detect::open_desktop_window;
use terracorsa_app::{
    serve_forever, serve_forever_with_window, set_live_daemon_port, start_server, WindowCommand,
    WindowHandler, DEFAULT_DAEMON_PORT,
};
use wry::WebViewBuilder;

#[cfg(target_os = "linux")]
mod linux_tray {
    use ksni::blocking::TrayMethods;
    use std::sync::Arc;
    use tao::event_loop::EventLoopProxy;
    use terracorsa_app::{
        live_tray_snapshot, register_tray_refresh, toggle_live_daemon_active, WindowCommand,
    };

    pub struct TerraCorsaTray {
        pub proxy: EventLoopProxy<WindowCommand>,
        pub port: u16,
    }

    fn build_tray_icon_pixmap() -> ksni::Icon {
        const SIZE: i32 = 24;
        let mut data = Vec::with_capacity((SIZE * SIZE * 4) as usize);
        let center = (SIZE as f32 - 1.0) * 0.5;
        for y in 0..SIZE {
            for x in 0..SIZE {
                let dx = x as f32 - center;
                let dy = y as f32 - center;
                let r = (dx * dx + dy * dy).sqrt();
                let (a, rr, gg, bb) = if r > 11.2 {
                    (0u8, 0u8, 0u8, 0u8)
                } else if r > 9.6 {
                    (255, 90, 168, 255)
                } else if (dx + dy * 0.35).abs() < 2.1 && dy > -7.0 && dy < 7.0 {
                    (255, 226, 236, 248)
                } else {
                    (255, 27, 29, 34)
                };
                data.extend_from_slice(&[a, rr, gg, bb]);
            }
        }
        ksni::Icon {
            width: SIZE,
            height: SIZE,
            data,
        }
    }

    impl ksni::Tray for TerraCorsaTray {
        fn id(&self) -> String {
            "terracorsa".to_string()
        }

        fn icon_name(&self) -> String {
            "applications-games".to_string()
        }

        fn icon_pixmap(&self) -> Vec<ksni::Icon> {
            vec![build_tray_icon_pixmap()]
        }

        fn title(&self) -> String {
            "TerraCorsa Live Daemon".to_string()
        }

        fn activate(&mut self, _x: i32, _y: i32) {
            let _ = self.proxy.send_event(WindowCommand::Restore);
        }

        fn menu(&self) -> Vec<ksni::MenuItem<Self>> {
            use ksni::menu::*;
            let snap = live_tray_snapshot();
            let status_label = if snap.active {
                format!("Estado: Activo ({} celdas)", snap.streamed_cells)
            } else {
                "Estado: En espera".to_string()
            };
            let toggle_label = if snap.active {
                "Pausar Live Streaming CSP".to_string()
            } else {
                "Activar Live Streaming CSP".to_string()
            };
            let toggle_icon = if snap.active {
                "media-playback-pause"
            } else {
                "media-playback-start"
            };
            let folder_label = format!("Abrir carpeta de pistas ({})", snap.tracks_dir.display());

            vec![
                StandardItem {
                    label: format!("TerraCorsa Live Daemon (127.0.0.1:{})", self.port),
                    enabled: false,
                    ..Default::default()
                }
                .into(),
                StandardItem {
                    label: status_label,
                    enabled: false,
                    ..Default::default()
                }
                .into(),
                MenuItem::Separator,
                StandardItem {
                    label: "Mostrar ventana de TerraCorsa".to_string(),
                    icon_name: "window-restore".to_string(),
                    activate: Box::new(|this: &mut Self| {
                        let _ = this.proxy.send_event(WindowCommand::Restore);
                    }),
                    ..Default::default()
                }
                .into(),
                StandardItem {
                    label: "Ocultar en bandeja (Modo 2º Plano)".to_string(),
                    icon_name: "go-down".to_string(),
                    activate: Box::new(|this: &mut Self| {
                        let _ = this.proxy.send_event(WindowCommand::Tray);
                    }),
                    ..Default::default()
                }
                .into(),
                StandardItem {
                    label: toggle_label,
                    icon_name: toggle_icon.to_string(),
                    activate: Box::new(|_| {
                        toggle_live_daemon_active();
                    }),
                    ..Default::default()
                }
                .into(),
                StandardItem {
                    label: folder_label,
                    icon_name: "folder-open".to_string(),
                    activate: Box::new(|_| {
                        let dir = live_tray_snapshot().tracks_dir;
                        let _ = std::fs::create_dir_all(&dir);
                        terracorsa_app::detect::open_folder(&dir);
                    }),
                    ..Default::default()
                }
                .into(),
                MenuItem::Separator,
                StandardItem {
                    label: "Salir de TerraCorsa".to_string(),
                    icon_name: "application-exit".to_string(),
                    activate: Box::new(|this: &mut Self| {
                        let _ = this.proxy.send_event(WindowCommand::Close);
                    }),
                    ..Default::default()
                }
                .into(),
            ]
        }
    }

    pub fn spawn(
        proxy: EventLoopProxy<WindowCommand>,
        port: u16,
    ) -> Option<ksni::blocking::Handle<TerraCorsaTray>> {
        let tray = TerraCorsaTray { proxy, port };
        match tray.assume_sni_available(true).spawn() {
            Ok(handle) => {
                let refresh_handle = handle.clone();
                register_tray_refresh(Arc::new(move || {
                    refresh_handle.update(|_| {});
                }));
                Some(handle)
            }
            Err(e) => {
                eprintln!("System tray service unavailable ({e}); continuing without tray icon.");
                None
            }
        }
    }
}

#[cfg(target_os = "linux")]
fn block_touchpad_pinch_recursive(widget: &gtk::Widget) {
    use gtk::prelude::*;
    widget.connect_event(|_, ev| {
        if ev.event_type() == gtk::gdk::EventType::TouchpadPinch {
            return gtk::glib::Propagation::Stop;
        }
        gtk::glib::Propagation::Proceed
    });
    if let Some(container) = widget.dynamic_cast_ref::<gtk::Container>() {
        for child in container.children() {
            block_touchpad_pinch_recursive(&child);
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut explicit_port: Option<u16> = None;
    let mut no_open = false;
    let mut start_tray = false;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--port" => {
                if let Some(p) = args.get(i + 1) {
                    explicit_port = p.parse().ok();
                    i += 1;
                }
            }
            "--no-open" | "--headless" => no_open = true,
            "--tray" => start_tray = true,
            _ => {}
        }
        i += 1;
    }

    let (listener, addr) = if let Some(port) = explicit_port {
        start_server(&format!("127.0.0.1:{port}"))
            .expect("Failed to bind TerraCorsa local UI server")
    } else {
        start_server(&format!("127.0.0.1:{DEFAULT_DAEMON_PORT}"))
            .or_else(|_| start_server("127.0.0.1:0"))
            .expect("Failed to bind TerraCorsa local UI server")
    };
    set_live_daemon_port(addr.port());
    terracorsa_app::regions::global().spawn_startup_update_check();
    terracorsa_app::textures::global().start_on_launch();
    let url = format!("http://{addr}/");
    println!("TerraCorsa Desktop Server listening at {url}");

    if no_open {
        if let Err(e) = serve_forever(listener) {
            eprintln!("Server error: {e}");
            std::process::exit(1);
        }
        return;
    }

    #[cfg(target_os = "linux")]
    if std::env::var_os("TERRACORSA_DISABLE_DMABUF").is_some()
        && std::env::var_os("WEBKIT_DISABLE_DMABUF_RENDERER").is_none()
    {
        std::env::set_var("WEBKIT_DISABLE_DMABUF_RENDERER", "1");
    }

    let event_loop = EventLoopBuilder::<WindowCommand>::with_user_event().build();
    let proxy = event_loop.create_proxy();

    let window = match WindowBuilder::new()
        .with_title("TerraCorsa")
        .with_decorations(false)
        .with_inner_size(LogicalSize::new(1440.0, 900.0))
        .with_min_inner_size(LogicalSize::new(1024.0, 680.0))
        .build(&event_loop)
    {
        Ok(w) => w,
        Err(e) => {
            eprintln!("Native window unavailable ({e}); falling back to browser launch.");
            open_desktop_window(&url);
            if let Err(err) = serve_forever(listener) {
                eprintln!("Server error: {err}");
                std::process::exit(1);
            }
            return;
        }
    };

    let handler_proxy = proxy.clone();
    let window_handler: WindowHandler = Arc::new(move |cmd| {
        let _ = handler_proxy.send_event(cmd);
    });

    let server_handle = std::thread::spawn(move || {
        if let Err(e) = serve_forever_with_window(listener, Some(window_handler)) {
            eprintln!("Server error: {e}");
        }
    });

    let ipc_proxy = proxy.clone();
    let builder = WebViewBuilder::new()
        .with_url(&url)
        .with_background_color((27, 28, 32, 255))
        .with_ipc_handler(move |req| {
            let cmd = match req.body().as_str() {
                "minimize" => Some(WindowCommand::Minimize),
                "maximize" => Some(WindowCommand::ToggleMaximize),
                "close" => Some(WindowCommand::Close),
                "drag" => Some(WindowCommand::Drag),
                "tray" => Some(WindowCommand::Tray),
                "restore" => Some(WindowCommand::Restore),
                _ => None,
            };
            if let Some(cmd) = cmd {
                let _ = ipc_proxy.send_event(cmd);
            }
        });

    #[cfg(target_os = "linux")]
    let webview_res = {
        use tao::platform::unix::WindowExtUnix;
        use wry::WebViewBuilderExtUnix;
        if let Some(vbox) = window.default_vbox() {
            builder.build_gtk(vbox)
        } else {
            builder.build_gtk(window.gtk_window())
        }
    };

    #[cfg(not(target_os = "linux"))]
    let webview_res = builder.build(&window);

    let webview = match webview_res {
        Ok(wv) => wv,
        Err(e) => {
            eprintln!("WebView unavailable ({e}); falling back to browser launch.");
            drop(window);
            open_desktop_window(&url);
            let _ = server_handle.join();
            return;
        }
    };

    #[cfg(target_os = "linux")]
    {
        use gtk::prelude::*;
        use tao::platform::unix::WindowExtUnix;
        use webkit2gtk::WebViewExt;
        use wry::WebViewExtUnix;

        let wk = webview.webview();
        wk.connect_context_menu(|_, _, _, _| true);
        wk.connect_notify_local(Some("zoom-level"), |wv, _| {
            if (wv.zoom_level() - 1.0).abs() > 1e-4 {
                wv.set_zoom_level(1.0);
            }
        });

        if let Some(vbox) = window.default_vbox() {
            block_touchpad_pinch_recursive(vbox.upcast_ref::<gtk::Widget>());
        } else {
            block_touchpad_pinch_recursive(wk.upcast_ref::<gtk::Widget>());
        }
    }

    if start_tray {
        window.set_visible(false);
    }

    #[cfg(target_os = "linux")]
    let tray_handle = linux_tray::spawn(proxy.clone(), addr.port());

    event_loop.run(move |event, _, control_flow| {
        *control_flow = ControlFlow::Wait;
        let _ = &webview;
        #[cfg(target_os = "linux")]
        let _ = &tray_handle;

        match event {
            Event::WindowEvent {
                event: WindowEvent::CloseRequested,
                ..
            } => {
                *control_flow = ControlFlow::Exit;
            }
            Event::UserEvent(cmd) => match cmd {
                WindowCommand::Minimize => window.set_minimized(true),
                WindowCommand::ToggleMaximize => window.set_maximized(!window.is_maximized()),
                WindowCommand::Close => *control_flow = ControlFlow::Exit,
                WindowCommand::Drag => {
                    let _ = window.drag_window();
                }
                WindowCommand::Tray => {
                    window.set_visible(false);
                    #[cfg(target_os = "linux")]
                    {
                        let port = addr.port();
                        let _ = std::process::Command::new("notify-send")
                            .args([
                                "TerraCorsa Live Streaming",
                                &format!(
                                    "Daemon activo en http://127.0.0.1:{port} (ventana minimizada para 0% GPU)"
                                ),
                            ])
                            .spawn();
                    }
                }
                WindowCommand::Restore => {
                    window.set_visible(true);
                    window.set_minimized(false);
                    window.set_focus();
                }
            },
            _ => {}
        }
    });
}
