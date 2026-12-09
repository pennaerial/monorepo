use crate::hooks::{use_subscription, UseSubscription};
use crate::ros::NodeHandle;
use chrono::{DateTime, Local};
use dioxus::html::geometry::PixelsVector2D;
use dioxus::prelude::*;
use ros_interfaces::rcl_interfaces::msg::Log;
use std::collections::VecDeque;
use std::rc::Rc;

/// how many logs a panel can hold before it starts dropping
const MAX_LOG_MESSAGES_DISPLAY: usize = 10_000;

struct LogEntry {
    id: u64, // want stable indexing/ids to avoid re-rendering
    line: String,
    level_class: &'static str,
}

impl LogEntry {
    fn display_timestamp(log: &Log) -> String {
        DateTime::from_timestamp(i64::from(log.stamp.sec), log.stamp.nanosec)
            .map(|timestamp| {
                timestamp
                    .with_timezone(&Local)
                    .format("%H:%M:%S%.3f")
                    .to_string()
            })
            .unwrap_or_else(|| format!("{}.{:09}", log.stamp.sec, log.stamp.nanosec))
    }

    fn level_color_class(log: &Log) -> &'static str {
        match log.level {
            Log::DEBUG => "text-sky-300",
            Log::INFO => "text-zinc-100",
            Log::WARN => "text-amber-300",
            Log::ERROR => "text-red-400",
            Log::FATAL => "text-red-400 font-semibold",
            _ => "text-zinc-200",
        }
    }

    fn display_line(log: &Log) -> String {
        let level = match log.level {
            Log::DEBUG => "DEBUG",
            Log::INFO => "INFO",
            Log::WARN => "WARN",
            Log::ERROR => "ERROR",
            Log::FATAL => "FATAL",
            _ => "UNKNOWN",
        };

        format!(
            "[{level}] [{}] [{}]: {}",
            Self::display_timestamp(log),
            log.name,
            log.msg
        )
    }
}

pub(crate) struct LogHistory {
    logs: VecDeque<LogEntry>,
    next_id: u64,
    cap: usize,
}

impl LogHistory {
    pub(crate) fn new() -> Self {
        LogHistory {
            logs: VecDeque::new(),
            next_id: 0,
            cap: MAX_LOG_MESSAGES_DISPLAY,
        }
    }

    pub(crate) fn add_log(&mut self, log: Log) {
        if self.logs.len() == self.cap {
            self.logs.pop_front();
        }
        self.logs.push_back(LogEntry {
            id: self.next_id,
            line: LogEntry::display_line(&log),
            level_class: LogEntry::level_color_class(&log),
        });
        self.next_id += 1;
    }

    fn logs_ref(&self) -> &VecDeque<LogEntry> {
        &self.logs
    }
}

#[component]
pub fn LogPanel() -> Element {
    const ROW_HEIGHT_PX: usize = 20;
    const OVERSCAN_ROWS: usize = 10;
    const BOTTOM_TOLERANCE_PX: f64 = 1.0;

    let logs = use_context::<SyncSignal<LogHistory>>();

    let mut scroll_container = use_signal(|| None::<Rc<MountedData>>);
    let mut scroll_top = use_signal(|| 0_usize);
    let mut viewport_height = use_signal(|| 0_usize);
    let mut follow_latest = use_signal(|| true);

    let bottom_scroll_top = use_memo(move || {
        let content_height = logs.read().logs_ref().len() * ROW_HEIGHT_PX;
        content_height.saturating_sub(viewport_height())
    });

    use_effect(move || {
        let bottom = bottom_scroll_top();
        if !follow_latest() || bottom == 0 {
            return;
        }
        let Some(container) = scroll_container() else {
            return;
        };
        spawn(async move {
            let _ = container
                .scroll(
                    PixelsVector2D::new(0.0, bottom as f64),
                    ScrollBehavior::Instant,
                )
                .await;
        });
    });

    let following = follow_latest();
    let scroll_top_px = if following {
        bottom_scroll_top()
    } else {
        scroll_top()
    };
    let viewport_height_px = viewport_height();
    let overflow_anchor = if following { "none" } else { "auto" };

    let history = logs.read();
    let entries = history.logs_ref();
    let len = entries.len();

    let first_visible = scroll_top_px / ROW_HEIGHT_PX;
    let visible_end = scroll_top_px
        .saturating_add(viewport_height_px)
        .div_ceil(ROW_HEIGHT_PX);

    let start = first_visible.saturating_sub(OVERSCAN_ROWS).min(len);
    let end = visible_end.saturating_add(OVERSCAN_ROWS).clamp(start, len);
    let top_px = start * ROW_HEIGHT_PX;
    let bottom_px = (len - end) * ROW_HEIGHT_PX;

    rsx! {

        div { class: "flex h-96 min-h-32 min-w-64 resize flex-col overflow-hidden pb-3 rounded-md border border-zinc-800 bg-[#111827] font-mono text-xs leading-5 text-zinc-200",
            h2 { class: "shrink-0 border-b border-zinc-600 px-4 py-2 font-medium text-zinc-100",
                "/rosout"
            }

            div {
                class: "min-h-0 flex-1 overflow-auto px-4",
                style: "overflow-anchor: {overflow_anchor};",
                onmounted: move |event| scroll_container.set(Some(event.data())),
                onresize: move |event| {
                    if let Ok(size) = event.get_content_box_size() {
                        viewport_height.set(size.height.round() as usize);
                    }
                },
                onscroll: move |event| {
                    let offset = event.scroll_top().max(0.0);
                    let top = offset.floor() as usize;
                    let height = event.client_height().max(0) as usize;
                    let at_bottom = f64::from(event.scroll_height()) - height as f64 - offset
                        <= BOTTOM_TOLERANCE_PX;

                    // New rows can arrive before the scroll event from our last jump to the bottom.
                    if at_bottom != *follow_latest.peek() && (at_bottom || top < *scroll_top.peek()) {
                        follow_latest.set(at_bottom);
                    }
                    scroll_top.set(top);
                    if height != *viewport_height.peek() {
                        viewport_height.set(height);
                    }
                },

                if len == 0 {
                    p { class: "text-zinc-500", "Waiting for log messages" }
                }

                div { style: "height: {top_px}px;" }

                for entry in entries.range(start..end) {
                    p {
                        key: "{entry.id}",
                        class: "truncate {entry.level_class}",
                        style: "height: {ROW_HEIGHT_PX}px; line-height: {ROW_HEIGHT_PX}px; margin: 0;",
                        title: "{entry.line}",
                        {entry.line.as_str()}
                    }
                }

                div { style: "height: {bottom_px}px;" }

            }

        }
    }
}
