// Generated raw Rust structs. No ROS runtime is required.

// Service structs follow ROS naming (e.g. Trigger_Request).
#![allow(non_camel_case_types)]

/// A ROS message that can be encoded to and decoded from encapsulated CDR bytes.
pub trait RosMessage: Sized + Send + 'static {
    /// Full ROS message type name, e.g. `std_msgs/msg/Int32`.
    const TYPE_NAME: &'static str;
    fn serialize(&self) -> Result<Vec<u8>, cdr::Error>;
    fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error>;
}

/// A ROS service type, tying its request and response messages together.
pub trait RosService {
    type Request: RosMessage;
    type Response: RosMessage;
    /// Full ROS type name, e.g. `std_srvs/srv/Trigger`.
    const TYPE_NAME: &'static str;
}

pub mod agent_msgs {

    pub mod msg {
        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct AgentState {
            pub uptime_seconds_valid: bool,
            pub uptime_seconds: u64,
            pub cpu_usage_percent: f32,
            pub ram_total_bytes: u64,
            pub ram_available_bytes: u64,
            pub soc_temperature_valid: bool,
            pub soc_temperature_celsius: f32,
            pub undervoltage_status_valid: bool,
            pub undervoltage_active: bool,
            pub undervoltage_since_boot: bool,
        }

        impl crate::RosMessage for AgentState {
            const TYPE_NAME: &'static str = "agent_msgs/msg/AgentState";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}

pub mod builtin_interfaces {

    pub mod msg {
        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Time {
            pub sec: i32,
            pub nanosec: u32,
        }

        impl crate::RosMessage for Time {
            const TYPE_NAME: &'static str = "builtin_interfaces/msg/Time";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}

pub mod example_interfaces {

    pub mod srv {
        /// Marker type for the `example_interfaces/srv/AddTwoInts` service.
        pub struct AddTwoInts;

        impl crate::RosService for AddTwoInts {
            type Request = AddTwoInts_Request;
            type Response = AddTwoInts_Response;
            const TYPE_NAME: &'static str = "example_interfaces/srv/AddTwoInts";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct AddTwoInts_Request {
            pub a: i64,
            pub b: i64,
        }

        impl crate::RosMessage for AddTwoInts_Request {
            const TYPE_NAME: &'static str = "example_interfaces/srv/AddTwoInts_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct AddTwoInts_Response {
            pub sum: i64,
        }

        impl crate::RosMessage for AddTwoInts_Response {
            const TYPE_NAME: &'static str = "example_interfaces/srv/AddTwoInts_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}

pub mod geometry_msgs {

    pub mod msg {
        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Point {
            pub x: f64,
            pub y: f64,
            pub z: f64,
        }

        impl crate::RosMessage for Point {
            const TYPE_NAME: &'static str = "geometry_msgs/msg/Point";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Pose {
            pub position: crate::geometry_msgs::msg::Point,
            pub orientation: crate::geometry_msgs::msg::Quaternion,
        }

        impl crate::RosMessage for Pose {
            const TYPE_NAME: &'static str = "geometry_msgs/msg/Pose";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Quaternion {
            pub x: f64,
            pub y: f64,
            pub z: f64,
            pub w: f64,
        }

        impl crate::RosMessage for Quaternion {
            const TYPE_NAME: &'static str = "geometry_msgs/msg/Quaternion";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}

pub mod pennair_deployment_interfaces {

    pub mod msg {
        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct BuildOutputLine {
            pub stderr: bool,
            pub line: std::string::String,
        }

        impl crate::RosMessage for BuildOutputLine {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/msg/BuildOutputLine";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct DeploymentFile {
            pub path: std::string::String,
            pub size: u64,
            pub sha256: std::string::String,
        }

        impl crate::RosMessage for DeploymentFile {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/msg/DeploymentFile";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct DeploymentManifest {
            pub deployment_id: std::string::String,
            pub files: Vec<crate::pennair_deployment_interfaces::msg::DeploymentFile>,
            pub deletions: Vec<std::string::String>,
            pub restart: bool,
        }

        impl crate::RosMessage for DeploymentManifest {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/msg/DeploymentManifest";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }

    pub mod srv {
        /// Marker type for the `pennair_deployment_interfaces/srv/Activate` service.
        pub struct Activate;

        impl crate::RosService for Activate {
            type Request = Activate_Request;
            type Response = Activate_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Activate";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Activate_Request {
            pub deployment_id: std::string::String,
            pub proof: [u8; 32],
        }

        impl crate::RosMessage for Activate_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Activate_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Activate_Response {
            pub deployment_id: std::string::String,
            pub files: u64,
            pub deletions: u64,
        }

        impl crate::RosMessage for Activate_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Activate_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/Authenticate` service.
        pub struct Authenticate;

        impl crate::RosService for Authenticate {
            type Request = Authenticate_Request;
            type Response = Authenticate_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Authenticate";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Authenticate_Request {
            pub proof: [u8; 32],
        }

        impl crate::RosMessage for Authenticate_Request {
            const TYPE_NAME: &'static str =
                "pennair_deployment_interfaces/srv/Authenticate_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Authenticate_Response {
            pub authenticated: bool,
        }

        impl crate::RosMessage for Authenticate_Response {
            const TYPE_NAME: &'static str =
                "pennair_deployment_interfaces/srv/Authenticate_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/BeginFile` service.
        pub struct BeginFile;

        impl crate::RosService for BeginFile {
            type Request = BeginFile_Request;
            type Response = BeginFile_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/BeginFile";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct BeginFile_Request {
            pub deployment_id: std::string::String,
            pub path: std::string::String,
        }

        impl crate::RosMessage for BeginFile_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/BeginFile_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct BeginFile_Response {
            pub path: std::string::String,
            pub offset: u64,
        }

        impl crate::RosMessage for BeginFile_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/BeginFile_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/Build` service.
        pub struct Build;

        impl crate::RosService for Build {
            type Request = Build_Request;
            type Response = Build_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Build";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Build_Request {
            pub deployment_id: std::string::String,
            pub proof: [u8; 32],
        }

        impl crate::RosMessage for Build_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Build_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Build_Response {
            pub deployment_id: std::string::String,
            pub success: bool,
            pub exit_code_valid: bool,
            pub exit_code: i32,
            pub output: Vec<crate::pennair_deployment_interfaces::msg::BuildOutputLine>,
        }

        impl crate::RosMessage for Build_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Build_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/CompleteFile` service.
        pub struct CompleteFile;

        impl crate::RosService for CompleteFile {
            type Request = CompleteFile_Request;
            type Response = CompleteFile_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/CompleteFile";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct CompleteFile_Request {
            pub deployment_id: std::string::String,
            pub path: std::string::String,
        }

        impl crate::RosMessage for CompleteFile_Request {
            const TYPE_NAME: &'static str =
                "pennair_deployment_interfaces/srv/CompleteFile_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct CompleteFile_Response {
            pub path: std::string::String,
        }

        impl crate::RosMessage for CompleteFile_Response {
            const TYPE_NAME: &'static str =
                "pennair_deployment_interfaces/srv/CompleteFile_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/Health` service.
        pub struct Health;

        impl crate::RosService for Health {
            type Request = Health_Request;
            type Response = Health_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Health";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Health_Request {
            pub structure_needs_at_least_one_member: u8,
        }

        impl crate::RosMessage for Health_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Health_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Health_Response {
            pub agent_name: std::string::String,
            pub uptime_seconds: u64,
        }

        impl crate::RosMessage for Health_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Health_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/Hello` service.
        pub struct Hello;

        impl crate::RosService for Hello {
            type Request = Hello_Request;
            type Response = Hello_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Hello";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Hello_Request {
            pub protocol_version: u16,
        }

        impl crate::RosMessage for Hello_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Hello_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Hello_Response {
            pub protocol_version: u16,
            pub agent_name: std::string::String,
            pub auth_challenge: std::string::String,
        }

        impl crate::RosMessage for Hello_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Hello_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/Inventory` service.
        pub struct Inventory;

        impl crate::RosService for Inventory {
            type Request = Inventory_Request;
            type Response = Inventory_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Inventory";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Inventory_Request {
            pub structure_needs_at_least_one_member: u8,
        }

        impl crate::RosMessage for Inventory_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Inventory_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Inventory_Response {
            pub deployment_id: std::string::String,
            pub files: Vec<std::string::String>,
        }

        impl crate::RosMessage for Inventory_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Inventory_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/Prepare` service.
        pub struct Prepare;

        impl crate::RosService for Prepare {
            type Request = Prepare_Request;
            type Response = Prepare_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Prepare";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Prepare_Request {
            pub manifest: crate::pennair_deployment_interfaces::msg::DeploymentManifest,
            pub proof: [u8; 32],
        }

        impl crate::RosMessage for Prepare_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Prepare_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Prepare_Response {
            pub deployment_id: std::string::String,
            pub required_files: Vec<std::string::String>,
        }

        impl crate::RosMessage for Prepare_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Prepare_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/Restart` service.
        pub struct Restart;

        impl crate::RosService for Restart {
            type Request = Restart_Request;
            type Response = Restart_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Restart";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Restart_Request {
            pub deployment_id: std::string::String,
            pub proof: [u8; 32],
        }

        impl crate::RosMessage for Restart_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Restart_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Restart_Response {
            pub deployment_id: std::string::String,
            pub service: std::string::String,
        }

        impl crate::RosMessage for Restart_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/Restart_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/WriteChunk` service.
        pub struct WriteChunk;

        impl crate::RosService for WriteChunk {
            type Request = WriteChunk_Request;
            type Response = WriteChunk_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/WriteChunk";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct WriteChunk_Request {
            pub offset: u64,
            pub data: Vec<u8>,
        }

        impl crate::RosMessage for WriteChunk_Request {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/WriteChunk_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct WriteChunk_Response {
            pub path: std::string::String,
            pub next_offset: u64,
        }

        impl crate::RosMessage for WriteChunk_Response {
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/WriteChunk_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}

pub mod rcl_interfaces {

    pub mod msg {
        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Log {
            pub stamp: crate::builtin_interfaces::msg::Time,
            pub level: u8,
            pub name: std::string::String,
            pub msg: std::string::String,
            pub file: std::string::String,
            pub function: std::string::String,
            pub line: u32,
        }

        impl Log {
            pub const DEBUG: u8 = 10;
            pub const INFO: u8 = 20;
            pub const WARN: u8 = 30;
            pub const ERROR: u8 = 40;
            pub const FATAL: u8 = 50;
        }

        impl crate::RosMessage for Log {
            const TYPE_NAME: &'static str = "rcl_interfaces/msg/Log";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}

pub mod std_msgs {

    pub mod msg {
        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Float64 {
            pub data: f64,
        }

        impl crate::RosMessage for Float64 {
            const TYPE_NAME: &'static str = "std_msgs/msg/Float64";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Int32 {
            pub data: i32,
        }

        impl crate::RosMessage for Int32 {
            const TYPE_NAME: &'static str = "std_msgs/msg/Int32";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct String {
            pub data: std::string::String,
        }

        impl crate::RosMessage for String {
            const TYPE_NAME: &'static str = "std_msgs/msg/String";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}

pub mod std_srvs {

    pub mod srv {
        /// Marker type for the `std_srvs/srv/Trigger` service.
        pub struct Trigger;

        impl crate::RosService for Trigger {
            type Request = Trigger_Request;
            type Response = Trigger_Response;
            const TYPE_NAME: &'static str = "std_srvs/srv/Trigger";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Trigger_Request {
            pub structure_needs_at_least_one_member: u8,
        }

        impl crate::RosMessage for Trigger_Request {
            const TYPE_NAME: &'static str = "std_srvs/srv/Trigger_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct Trigger_Response {
            pub success: bool,
            pub message: std::string::String,
        }

        impl crate::RosMessage for Trigger_Response {
            const TYPE_NAME: &'static str = "std_srvs/srv/Trigger_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}
