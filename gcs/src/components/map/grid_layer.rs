use dioxus::prelude::*;

use super::LAYER_STYLE;
use crate::map::{grid, Field, FieldPoint, Viewport, FIELD_LENGTH_M, FIELD_WIDTH_M};

/// Squares should be at least this big on screen; the grid picks 1/2/5/10/... m to match.
const MIN_CELL_PX: f64 = 40.0;
const GOAL_COLOR: &str = "#16a34a";

/// Metric grid squares, the field outline, and the goal edge. Replaces map imagery.
#[component]
pub fn GridLayer(viewport: Viewport) -> Element {
    let bounds = Field::bounds();
    // Anchored on the start-edge corner, so grid squares line up with the field.
    let grid = grid(&viewport, bounds.min, MIN_CELL_PX);
    // All lines in one <path> ("M x,y L x,y" per line) instead of hundreds of elements.
    let lines: String = grid
        .lines
        .iter()
        .map(|(a, b)| format!("M{:.1},{:.1}L{:.1},{:.1}", a.x, a.y, b.x, b.y))
        .collect();

    // The field is upright on screen, so its outline is a plain rectangle.
    let (top_left, bottom_right) = (
        viewport.project(FieldPoint::new(bounds.min.x, bounds.max.y)),
        viewport.project(FieldPoint::new(bounds.max.x, bounds.min.y)),
    );
    let goal_top = viewport.project(FieldPoint::new(FIELD_LENGTH_M, FIELD_WIDTH_M / 2.0));
    let goal_bottom = viewport.project(FieldPoint::new(FIELD_LENGTH_M, -FIELD_WIDTH_M / 2.0));
    let goal_label = viewport.project(FieldPoint::new(FIELD_LENGTH_M, 0.0));
    let (label_x, label_y) = (goal_label.x + 14.0, goal_label.y);

    let label = if grid.spacing_m < 1.0 {
        format!("grid {:.0} cm", grid.spacing_m * 100.0)
    } else {
        format!("grid {:.0} m", grid.spacing_m)
    };

    rsx! {
        svg { style: LAYER_STYLE,
            path { d: lines, stroke: "rgb(113 113 122 / 0.35)", stroke_width: "1", fill: "none" }
            rect {
                x: top_left.x,
                y: top_left.y,
                width: bottom_right.x - top_left.x,
                height: bottom_right.y - top_left.y,
                fill: "rgb(250 204 21 / 0.08)",
                stroke: "#a16207",
                stroke_width: "2",
            }
            // Goal: the whole far edge, not a point.
            line {
                x1: goal_top.x,
                y1: goal_top.y,
                x2: goal_bottom.x,
                y2: goal_bottom.y,
                stroke: GOAL_COLOR,
                stroke_width: "5",
                stroke_linecap: "round",
            }
            text {
                x: label_x,
                y: label_y,
                transform: "rotate(90 {label_x} {label_y})",
                text_anchor: "middle",
                fill: GOAL_COLOR,
                font_family: "sans-serif",
                font_size: "12",
                font_weight: "bold",
                letter_spacing: "2",
                "GOAL"
            }
        }
        div { style: "position: absolute; left: 12px; bottom: 12px; padding: 2px 8px; border-radius: 4px; background: rgb(255 255 255 / 0.8); color: #3f3f46; font: 12px sans-serif; pointer-events: none;",
            "{label}"
        }
    }
}
