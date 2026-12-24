//! The machining simulation panel: shows while a `cam.simulate.show` preview is up. A timeline
//! slider, play and pause, speed, single steps and where the program stands; every change runs
//! `cam.simulate.show`, so the viewport's stock, tool and path follow. Closing runs
//! `cam.simulate.hide`.

use serde_json::json;

use crate::SolveApp;
use solidcraft_engine::cmd::cam_verify::Shade;
use solidcraft_engine::schema::cam_verify::VerifyResult;
use solidcraft_theme::Tokens;

/// Playback state, kept in egui's frame data (not part of the design).
#[derive(Clone, Copy, Debug, Default)]
struct Playback {
    playing: bool,
    /// Index into [`SPEEDS`].
    speed: usize,
    /// The slider's value, 0..1 of the program's time.
    progress: f64,
}

const SPEEDS: [f64; 6] = [1.0, 4.0, 16.0, 64.0, 256.0, 1024.0];

fn state_id() -> egui::Id {
    egui::Id::unique("sc_cam_sim_playback")
}

/// The colour of a shade of the checked part.
pub(crate) fn shade_color(t: &Tokens, shade: Shade) -> egui::Color32 {
    match shade {
        Shade::LeftLittle => t.warning.lerp_to_gamma(t.body, 0.55),
        Shade::Left => t.warning.lerp_to_gamma(t.body, 0.2),
        Shade::LeftMuch => t.warning.lerp_to_gamma(t.error, 0.35),
        Shade::OverLittle => t.error.lerp_to_gamma(t.body, 0.4),
        Shade::Over => t.error,
        Shade::OnPurpose => t.accent,
        Shade::NotChecked => t.text_dim,
    }
}

/// The result of `cam.verify` while its colours are shown: the verdict, what is wrong and where,
/// and what the colours mean.
fn show_check(app: &mut SolveApp, ctx: &egui::Context) {
    use solidcraft_ui_text::tr;
    let Some(check) = solidcraft_engine::cmd::cam_verify::shown(&app.session).cloned() else { return };
    let t = Tokens::get();
    let reply = &check.reply;
    let (verdict, color) = match reply.result {
        VerifyResult::Pass => (tr("cam.verify.pass"), t.agent_ok),
        VerifyResult::Fail => (tr("cam.verify.fail"), t.error),
        VerifyResult::NotChecked => (tr("cam.verify.not_checked"), t.warning),
        VerifyResult::OutOfDate => (tr("cam.verify.out_of_date"), t.error),
    };
    let area = ctx.content_rect();
    let closed = crate::ui_kit::Window::new(egui::Id::unique("sc_cam_verify"), "ws_manufacture", solidcraft_ui_text::tr_label("Verify Part"))
        // Down at the side, off the part it reports on.
        .placed(egui::Align2::LEFT_BOTTOM, egui::pos2(area.left() + t.space_24 * 11.0, area.bottom() - t.space_24 * 3.0))
        .show_body(ctx, |ui| {
            ui.label(egui::RichText::new(verdict).color(color).strong());
            for i in reply.notice["issues"].as_array().into_iter().flatten() {
                let Some(text) = i["message"].as_str() else { continue };
                let color = match i["severity"].as_str() {
                    Some("error") => t.error,
                    Some("warning") => t.warning,
                    _ => t.text_dim,
                };
                ui.add(egui::Label::new(egui::RichText::new(text).color(color).small()).wrap());
            }
            ui.add_space(t.space_8);
            for (shades, text) in [
                (&[Shade::LeftLittle, Shade::Left, Shade::LeftMuch][..], "cam.verify.legend_left"),
                (&[Shade::OverLittle, Shade::Over][..], "cam.verify.legend_over"),
                (&[Shade::OnPurpose][..], "cam.verify.legend_purpose"),
                (&[Shade::NotChecked][..], "cam.verify.legend_not_checked"),
            ] {
                if check.patches.iter().any(|p| shades.contains(&p.0)) {
                    ui.horizontal(|ui| {
                        for s in shades {
                            ui.label(egui::RichText::new("■").color(shade_color(&t, *s)));
                        }
                        ui.label(egui::RichText::new(tr(text)).small());
                    });
                }
            }
        });
    if closed {
        let _ = app.run("cam.simulate.hide", json!({}));
    }
}

pub fn show(app: &mut SolveApp, ctx: &egui::Context) {
    show_check(app, ctx);
    let Some(preview) = app.session.cam.preview.clone() else {
        ctx.data_mut(|d| d.remove::<Playback>(state_id()));
        return;
    };
    let t = Tokens::get();
    let mut pb: Playback = ctx.data(|d| d.get_temp(state_id())).unwrap_or(Playback { progress: preview.progress, ..Default::default() });

    let mut want: Option<serde_json::Value> = None;
    let setup = preview.setup;
    let closed = crate::ui_kit::Window::new(egui::Id::unique("sc_cam_sim"), "ws_manufacture", solidcraft_ui_text::tr_label("Machining Simulation"))
        .show_body(ctx, |ui| {
            let op: String = preview.operation.as_ref().map_or_else(|| solidcraft_ui_text::tr_label("no operation").to_string(), |(_, n)| n.clone());
            crate::ui_kit::caption(ui, "Operation", &format!("{op}  ({} / {} moves)", preview.move_index + 1, preview.total_moves));
            crate::ui_kit::caption(ui, "Time", &format!("{:.0} s / {:.0} s", preview.time_s, preview.total_time_s));
            // The depth check (`cam.simulate` reports the same moves): drawn red on the path.
            if !preview.over_depth.is_empty() {
                let count = preview.over_depth.len().to_string();
                let depth = format!("{:.1}", preview.over_depth_max_mm);
                crate::ui_kit::warning_caption(
                    ui,
                    "Operation",
                    &solidcraft_ui_text::format("cam.sim_over_depth", &[("count", &count), ("depth", &depth)]),
                );
            }
            ui.add_space(t.space_8);
            let mut progress = pb.progress;
            let resp = crate::ui_kit::slider(
                ui,
                &mut progress,
                0.0..=1.0,
                crate::ui_kit::Slider { show_value: false, integer: false, ..Default::default() },
            );
            if resp.dragged() || resp.changed() {
                pb.playing = false;
            }
            if (progress - pb.progress).abs() > 1e-9 {
                pb.progress = progress;
                want = Some(json!({"setup": setup, "progress": progress}));
            }
            ui.add_space(t.space_8);
            ui.horizontal(|ui| {
                let label = if pb.playing { "Pause" } else { "Play" };
                if crate::ui_kit::button(ui, solidcraft_ui_text::tr_label(label), crate::ui_kit::Button::Small).clicked() {
                    if !pb.playing && pb.progress >= 1.0 - 1e-9 {
                        pb.progress = 0.0;
                        want = Some(json!({"setup": setup, "progress": 0.0}));
                    }
                    pb.playing = !pb.playing;
                }
                if crate::ui_kit::button(ui, solidcraft_ui_text::tr_label("◂ Move"), crate::ui_kit::Button::Small)
                    .on_hover_text(solidcraft_ui_text::tr_label("Back one move"))
                    .clicked()
                {
                    pb.playing = false;
                    want = Some(json!({"setup": setup, "step": -1}));
                }
                if crate::ui_kit::button(ui, solidcraft_ui_text::tr_label("Move ▸"), crate::ui_kit::Button::Small)
                    .on_hover_text(solidcraft_ui_text::tr_label("On one move"))
                    .clicked()
                {
                    pb.playing = false;
                    want = Some(json!({"setup": setup, "step": 1}));
                }
                ui.separator();
                let labels = ["1×", "4×", "16×", "64×", "256×", "1024×"];
                let width = crate::ui_kit::ContentWidth::button(ui, "1024×") * 6.0;
                ui.allocate_ui(egui::vec2(width, crate::ui_kit::row_height()), |ui| {
                    crate::ui_kit::segmented(ui, &mut pb.speed, &labels, Default::default());
                });
            });
            if pb.playing {
                let dt = f64::from(ui.input(|i| i.stable_dt).min(0.1));
                let speed = SPEEDS.get(pb.speed).copied().unwrap_or(1.0);
                let total = preview.total_time_s.max(1e-6);
                let next = (pb.progress + dt * speed / total).min(1.0);
                if next >= 1.0 {
                    pb.playing = false;
                }
                pb.progress = next;
                want = Some(json!({"setup": setup, "progress": next}));
                ui.ctx().request_repaint();
            }
        });
    if closed {
        let _ = app.run("cam.simulate.hide", json!({}));
        ctx.data_mut(|d| d.remove::<Playback>(state_id()));
        return;
    }
    if let Some(params) = want {
        // Play and the slider keep their own clock; a single-move step takes where the step
        // landed, so the slider follows it.
        let stepped = params.get("step").is_some();
        match app.run("cam.simulate.show", params) {
            Ok(v) => {
                if stepped && let Some(p) = v.get("progress").and_then(serde_json::Value::as_f64) {
                    pb.progress = p;
                }
            }
            Err(e) => {
                pb.playing = false;
                app.set_status(e, true);
            }
        }
    }
    ctx.data_mut(|d| d.insert_temp(state_id(), pb));
}
