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

    pub mod srv {
        /// Marker type for the `pennair_deployment_interfaces/srv/ArchiveChallenge` service.
        pub struct ArchiveChallenge;

        impl crate::RosService for ArchiveChallenge {
            type Request = ArchiveChallenge_Request;
            type Response = ArchiveChallenge_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/ArchiveChallenge";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct ArchiveChallenge_Request {
            pub structure_needs_at_least_one_member: u8,
        }

        impl ArchiveChallenge_Request {
            pub const SERVICE_NAME: &'static str = "/pennair/deployment/archive_challenge";
        }

        impl crate::RosMessage for ArchiveChallenge_Request {
            const TYPE_NAME: &'static str =
                "pennair_deployment_interfaces/srv/ArchiveChallenge_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct ArchiveChallenge_Response {
            pub nonce: [u8; 32],
        }

        impl crate::RosMessage for ArchiveChallenge_Response {
            const TYPE_NAME: &'static str =
                "pennair_deployment_interfaces/srv/ArchiveChallenge_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        /// Marker type for the `pennair_deployment_interfaces/srv/UploadArchive` service.
        pub struct UploadArchive;

        impl crate::RosService for UploadArchive {
            type Request = UploadArchive_Request;
            type Response = UploadArchive_Response;
            const TYPE_NAME: &'static str = "pennair_deployment_interfaces/srv/UploadArchive";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct UploadArchive_Request {
            pub filename: std::string::String,
            pub size: u64,
            pub offset: u64,
            pub data: Vec<u8>,
            pub proof: [u8; 32],
        }

        impl UploadArchive_Request {
            pub const SERVICE_NAME: &'static str = "/pennair/deployment/upload_archive";
            pub const PROOF_CONTEXT: &'static str = "pennair:upload-archive:v1";
            pub const MAX_ARCHIVE_SIZE: u64 = 268435456;
            pub const MAX_CHUNK_SIZE: u32 = 262144;
            pub const MIN_TOKEN_SIZE: u32 = 32;
        }

        impl crate::RosMessage for UploadArchive_Request {
            const TYPE_NAME: &'static str =
                "pennair_deployment_interfaces/srv/UploadArchive_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct UploadArchive_Response {
            pub received: u64,
        }

        impl crate::RosMessage for UploadArchive_Response {
            const TYPE_NAME: &'static str =
                "pennair_deployment_interfaces/srv/UploadArchive_Response";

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
