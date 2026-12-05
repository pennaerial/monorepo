use crate::components::{Button, LogPanel, SideBar};
use crate::ros::NodeHandle;
use dioxus::prelude::*;
use gcs::deployment::{BrowserDeployment, DeploymentClient, DeploymentProgress};
use ros_interfaces::std_srvs;
use std::time::Duration;

const SERVICE_TIMEOUT: Duration = Duration::from_secs(5);
const DRONE_ONE: &'static str = "uav_0";

// For single vs fleet vehicle launches
#[derive(Clone, Copy, PartialEq)]
enum MissionControlMode {
    Standalone,
    Fleet,
}

impl MissionControlMode {
    fn label(&self) -> &'static str {
        match self {
            Self::Standalone => "Standalone",
            Self::Fleet => "Fleet",
        }
    }
}

#[component]
pub fn MissionControl() -> Element {
    let node = use_context::<NodeHandle>();
    let mut control_mode = use_signal(|| MissionControlMode::Standalone);
    let mut server_url = use_signal(|| "ws://localhost:8765".to_owned());
    let mut connection_status = use_signal(String::new);

    rsx! {
        div { class: "app-layout",
            SideBar {}

            main { class: "min-w-0 flex-1 box-border p-2",

                // Mission control header
                section { class: "flex items-center justify-between",
                    h1 { "Mission Control" }

                    label { r#for: "mission-control-mode", "Mode: {control_mode().label()}" }
                    select {
                        id: "mission-control-mode",
                        oninput: move |event| match event.value().as_str() {
                            "standalone" => control_mode.set(MissionControlMode::Standalone),
                            "fleet" => control_mode.set(MissionControlMode::Fleet),
                            _ => {}
                        },
                        option { value: "standalone", "Standalone" }
                        option { value: "fleet", "Fleet" }
                    }

                    input {
                        r#type: "url",
                        aria_label: "Foxglove server URL",
                        value: "{server_url}",
                        placeholder: "ws://air-04.local:8766",
                        oninput: move |event| server_url.set(event.value()),
                    }

                    Button {
                        label: "Connect Foxglove",
                        onclick: move |_| {
                            let node = node.clone();
                            let url = server_url.read().clone();
                            async move {
                                connection_status.set(match node.connect(&url).await {
                                    Ok(()) => format!("Connected to {url}"),
                                    Err(error) => format!("Connection failed: {error}"),
                                });
                            }
                        },
                    }
                }

                p { role: "status", "{connection_status}" }
                DeploymentPanel {}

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
fn DeploymentPanel() -> Element {
    let node = use_context::<NodeHandle>();
    let mut token = use_signal(String::new);
    let mut selected = use_signal(|| None::<BrowserDeployment>);
    let mut status = use_signal(|| "Select the repository folder to deploy".to_owned());

    rsx! {
        section { class: "rounded-lg border border-slate-200 bg-whitebg p-4",
            h2 { class: "mb-3 font-semibold", "Deploy to Raspberry Pi" }
            div { class: "flex flex-wrap items-center gap-3",
                input {
                    r#type: "password",
                    aria_label: "Deployment token",
                    placeholder: "Deployment token",
                    value: "{token}",
                    oninput: move |event| token.set(event.value()),
                }
                input {
                    r#type: "file",
                    aria_label: "Repository folder",
                    directory: true,
                    multiple: true,
                    onchange: move |event| {
                        let files = event.files();
                        async move {
                            status.set(format!("Reading and hashing {} selected files", files.len()));
                            match BrowserDeployment::from_selected_folder(files, true).await {
                                Ok(deployment) => {
                                    status.set(format!("Ready to deploy {} files", deployment.manifest.files.len()));
                                    selected.set(Some(deployment));
                                }
                                Err(error) => {
                                    selected.set(None);
                                    status.set(format!("Folder selection failed: {error}"));
                                }
                            }
                        }
                    },
                }
                Button {
                    label: "Deploy selected repository",
                    onclick: move |_| {
                        let node = node.clone();
                        let token = token.read().clone();
                        async move {
                            let Some(mut deployment) = selected.write().take() else {
                                status.set("Select the repository folder before deploying".into());
                                return;
                            };
                            status.set("Authenticating deployment session".into());
                            let result = match DeploymentClient::authenticate(node, token).await {
                                Ok(mut client) => client
                                    .deploy(&mut deployment, |progress| status.set(progress_message(progress)))
                                    .await,
                                Err(error) => Err(error),
                            };
                            selected.set(Some(deployment));
                            if let Err(error) = result {
                                status.set(format!("Deployment failed: {error}"));
                            }
                        }
                    },
                }
            }
            p { role: "status", class: "mt-3 break-words text-sm text-slate-600", "{status}" }
        }
    }
}

fn progress_message(progress: DeploymentProgress) -> String {
    match progress {
        DeploymentProgress::Prepared { files, required } => {
            format!("Prepared {files} files. {required} require transfer")
        }
        DeploymentProgress::FileStaged {
            path,
            completed,
            total,
        } => {
            format!("Staged {path} ({completed}/{total})")
        }
        DeploymentProgress::Activated { files, deletions } => {
            format!("Activated {files} files and applied {deletions} deletions")
        }
        DeploymentProgress::BuildOutput(line) => line.line,
        DeploymentProgress::Restarted { service } => format!("Restarted {service}"),
        DeploymentProgress::Complete { deployment_id } => {
            format!("Deployment {deployment_id} completed")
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
