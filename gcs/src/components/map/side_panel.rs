use dioxus::prelude::*;

use crate::components::Button;
use crate::map::{use_map_state, Calibration, Instruction};

const PANEL_STYLE: &str =
    "flex: 0 1 200px; min-width: 160px; display: flex; flex-direction: column; gap: 12px; overflow-y: auto;";
const CARD_STYLE: &str = "padding: 12px 14px; border-radius: 8px; background: white; box-shadow: 0 1px 2px rgb(0 0 0 / 0.06); display: flex; flex-direction: column; gap: 8px; color: #3f3f46; font: 13px/1.4 sans-serif;";
const HEADING_STYLE: &str = "margin: 0; font-size: 11px; font-weight: 600; letter-spacing: 0.06em; text-transform: uppercase; color: #71717a;";

/// Panel to the left of the map: mission readouts and the calibration controls.
/// Add new sections here as cards.
#[component]
pub fn MapSidePanel() -> Element {
    rsx! {
        aside { style: PANEL_STYLE,
            GuidanceCard {}
            DistanceCard {}
            CalibrationCard {}
        }
    }
}

/// Next move for the person, assuming they face the goal.
#[component]
fn GuidanceCard() -> Element {
    let map_state = use_map_state();
    let guidance = map_state.read().guidance();

    rsx! {
        section { style: CARD_STYLE,
            h2 { style: HEADING_STYLE, "Guidance" }
            match guidance {
                None => rsx! {
                    div { style: "color: #a1a1aa;", "No GPS position yet" }
                },
                Some(g) if g.instruction == Instruction::Arrived => rsx! {
                    div { style: "font-size: 18px; font-weight: 600; color: #16a34a;",
                        "{g.instruction.text()}"
                    }
                },
                Some(g) => rsx! {
                    div { style: "display: flex; align-items: center; gap: 10px;",
                        // Up = straight ahead (toward the goal). Positive angles are to
                        // the left, i.e. counter-clockwise, hence the minus sign.
                        svg {
                            style: "width: 36px; height: 36px; flex: none; transform: rotate({-g.angle_deg:.0}deg);",
                            view_box: "0 0 24 24",
                            path {
                                d: "M12 2 L20 14 H15 V22 H9 V14 H4 Z",
                                fill: "#0284c7",
                            }
                        }
                        div {
                            div { style: "font-size: 18px; font-weight: 600; color: #0f172a;",
                                "{g.instruction.text()}"
                            }
                            div { "{g.distance_m:.1} m to the next point" }
                        }
                    }
                    if g.turns_after > 0 {
                        div { style: "color: #71717a;",
                            "then {g.turns_after} more turn"
                            if g.turns_after > 1 { "s" }
                        }
                    }
                    div { style: "color: #a1a1aa; font-size: 11px;",
                        "Assumes you're facing the goal."
                    }
                },
            }
        }
    }
}

#[component]
fn DistanceCard() -> Element {
    let map_state = use_map_state();
    let distance = map_state.read().distance_to_goal_m();

    rsx! {
        section { style: CARD_STYLE,
            h2 { style: HEADING_STYLE, "Distance to goal" }
            match distance {
                Some(metres) => rsx! {
                    div { style: "font-size: 24px; font-weight: 600; color: #0f172a;",
                        "{metres:.1} m"
                    }
                },
                None => rsx! {
                    div { style: "color: #a1a1aa;", "No GPS position yet" }
                },
            }
        }
    }
}

/// Two-step calibration. The map re-fits itself when the field changes.
#[component]
fn CalibrationCard() -> Element {
    let mut map_state = use_map_state();
    // Last error, cleared on the next press.
    let mut error = use_signal(|| None::<String>);
    let calibration = map_state.read().calibration;

    let (button, hint) = match calibration {
        Calibration::Uncalibrated => (
            "Calibrate",
            "Showing a placeholder field. Stand in the middle of the start edge, facing down the field, and press Calibrate.",
        ),
        Calibration::Started { .. } => (
            "Set direction",
            "Now walk 10-15 m straight down the field, then press Set direction.",
        ),
        Calibration::Calibrated => ("Recalibrate", "Field calibrated."),
    };

    rsx! {
        section { style: CARD_STYLE,
            h2 { style: HEADING_STYLE, "Field calibration" }
            if let Some(message) = error() {
                p { style: "margin: 0; color: #b91c1c;", "{message}" }
            } else {
                p { style: "margin: 0;", "{hint}" }
            }
            div { style: "display: flex; gap: 8px;",
                Button {
                    label: button,
                    onclick: move |_| {
                        let result = map_state.write().press_calibrate();
                        error.set(result.err().map(|e| e.to_string()));
                    },
                }
                if matches!(calibration, Calibration::Started { .. }) {
                    Button {
                        label: "Cancel",
                        onclick: move |_| {
                            error.set(None);
                            map_state.write().cancel_calibration();
                        },
                    }
                }
            }
        }
    }
}
