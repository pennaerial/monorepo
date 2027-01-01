use crate::components::{ArchiveDeployment, Button, LogPanel, SideBar};
use crate::components::ui::select::{Select, SelectOption};
use crate::ros::NodeHandle;
use dioxus::prelude::*;
use ros_interfaces::std_srvs;
use std::time::Duration;
use strum::{Display, EnumIter, IntoEnumIterator};

const SERVICE_TIMEOUT: Duration = Duration::from_secs(5);
const DRONE_ONE: &'static str = "uav_0";

// For single vs fleet vehicle launches
#[derive(Clone, Copy, PartialEq, Debug, Display, EnumIter)]
enum MissionControlMode {
    Standalone,
    Fleet,
}

#[component]
pub fn MissionControl() -> Element {
    let node = use_context::<NodeHandle>();
    let mut control_mode = use_signal(|| MissionControlMode::Standalone);

    rsx! {
        div { class: "app-layout",
            SideBar {}

            main { class: "min-w-0 flex-1 box-border p-2",

                // Mission control header
                section { class: "flex items-center justify-between mb-2",
                    h1 { "Mission Control" }

                    Select::<MissionControlMode> {
                        class: "w-40 [&>button]:w-full",
                        label: control_mode().to_string(),
                        default_value: control_mode(),
                        on_value_change: move |val: Option<MissionControlMode>| {
                            if let Some(new_mode) = val {
                                println!("{:?}", new_mode);
                                control_mode.set(new_mode);
                            }
                        },
                        for (index, mode) in MissionControlMode::iter().enumerate() {
                            SelectOption::<MissionControlMode> {
                                key: "{mode}",
                                index,
                                value: mode,
                                text_value: "{mode}",
                                "{mode}"
                            }
                        }
                    }

                    Button {
                        label: "Connect Foxglove Bridge",
                        onclick: move |_| {
                            let node = node.clone();
                            async move {
                                if let Err(e) = node.connect("ws://localhost:8765").await {
                                    info!("Failed: {:?},", e);
                                } else {
                                    info!("Successful connect")
                                }
                            }
                        },
                    }
                }

                ArchiveDeployment {}

                // change view based on standalone vs fleet
                match control_mode() {
                    MissionControlMode::Standalone => rsx! {
                        StandaloneControl {}
                    },
                    MissionControlMode::Fleet => rsx! {
                        FleetControl {}
                    },
                }

            }
        }
    }
}

#[component]
fn StandaloneControl() -> Element {
    let node = use_context::<NodeHandle>();
    let failsafe_node = node.clone();
    let mut trigger_result = use_signal(String::new);

    rsx! {
        // TODO: Think about creating some ServiceClient abstraction on top such that you
        // can repeat service calls to an initiailzed service, similar to create_client in ROS
        section { class: "rounded-lg border border-slate-200 bg-whitebg p-4",
            h2 { class: "mb-3 font-semibold", "Launching" }

            Button {
                label: "Start Mission Trigger",
                onclick: move |_| {
                    let node = node.clone();
                    async move {
                        let request = std_srvs::srv::Trigger_Request {
                            structure_needs_at_least_one_member: 0,
                        };
                        let result = node
                            .call_service::<
                                std_srvs::srv::Trigger,
                            >(
                                &format!("/{DRONE_ONE}/mode_manager/start_mission"),
                                &request,
                                SERVICE_TIMEOUT,
                            )
                            .await;
                        trigger_result
                            .set(
                                match result {
                                    Ok(response) => {
                                        format!(
                                            "/{DRONE_ONE}/mode_manager/start_mission: launch success = {}",
                                            response.success,
                                        )
                                    }
                                    Err(e) => format!("/{DRONE_ONE}/mode_manager/start_mission: {e}"),
                                },
                            );
                    }
                },
            }

            Button {
                label: "FailSafe",
                onclick: move |_| {
                    let node = failsafe_node.clone();
                    async move {
                        let request = std_srvs::srv::Trigger_Request {
                            structure_needs_at_least_one_member: 0,
                        };
                        let result = node
                            .call_service::<
                                std_srvs::srv::Trigger,
                            >(
                                &format!("/{DRONE_ONE}/mode_manager/failsafe"),
                                &request,
                                SERVICE_TIMEOUT,
                            )
                            .await;
                        trigger_result
                            .set(
                                match result {
                                    Ok(response) => {
                                        format!(
                                            "/{DRONE_ONE}/mode_manager/failsafe: launch success = {}",
                                            response.success,
                                        )
                                    }
                                    Err(e) => format!("/{DRONE_ONE}/mode_manager/failsafe: {e}"),
                                },
                            );
                    }
                },
            }

            if !trigger_result.read().is_empty() {
                p { class: "mb-3 break-words text-sm text-slate-600", "{trigger_result}" }
            }
        }

        section { class: "mt-8",
            h2 { class: "mb-3 text-lg font-semibold", "Log Panel" }

            LogPanel {}
        }
    }
}

#[component]
fn FleetControl() -> Element {
    let node = use_context::<NodeHandle>();
    let mut trigger_result = use_signal(String::new);

    let uav_ids: &[&str] = &["uav_0", "uav_1"];

    rsx! {
        section { class: "rounded-lg border border-slate-200 bg-whitebg p-4",
            h2 { class: "mb-3 font-semibold", "Launch" }

            Button {
                label: "Launch fleet (uav_0 and uav_1)",
                onclick: move |_| {
                    let node = node.clone();
                    async move {
                        let node = &node;
                        let calls: Vec<_> = uav_ids
                            .iter()
                            .copied()
                            .map(|id| async move {
                                let service = format!("/{id}/mode_manager/start_mission");
                                let request = std_srvs::srv::Trigger_Request {
                                    structure_needs_at_least_one_member: 0,
                                };

                                let result = node
                                    .call_service::<
                                        std_srvs::srv::Trigger,
                                    >(&service, &request, SERVICE_TIMEOUT)
                                    .await;

                                match result {
                                    Ok(response) => {
                                        format!("{id}: launch success = {}", response.success)
                                    }
                                    Err(error) => format!("{id}: {error}"),
                                }
                            })
                            .collect();
                        let results = futures_util::future::join_all(calls).await;
                        trigger_result.set(results.join("\n"));
                    }
                },
            }

            if !trigger_result.read().is_empty() {
                p { class: "whitespace-pre-line", "{trigger_result}" }
            }
        }

        section { class: "mt-8",
            h2 { class: "mb-3 text-lg font-semibold", "Log Panel" }
            LogPanel {}
        }
    }
}
