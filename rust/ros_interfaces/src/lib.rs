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

pub mod deployment_interfaces {

    pub mod srv {
        /// Marker type for the `deployment_interfaces/srv/BeginArchiveUpload` service.
        pub struct BeginArchiveUpload;

        impl crate::RosService for BeginArchiveUpload {
            type Request = BeginArchiveUpload_Request;
            type Response = BeginArchiveUpload_Response;
            const TYPE_NAME: &'static str = "deployment_interfaces/srv/BeginArchiveUpload";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct BeginArchiveUpload_Request {
            pub filename: std::string::String,
            pub archive_size_bytes: u64,
        }

        impl BeginArchiveUpload_Request {
            pub const MAX_ARCHIVE_SIZE: u64 = 268435456;
        }

        impl crate::RosMessage for BeginArchiveUpload_Request {
            const TYPE_NAME: &'static str = "deployment_interfaces/srv/BeginArchiveUpload_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct BeginArchiveUpload_Response {
            pub success: bool,
            pub message: std::string::String,
            pub upload_token: [u8; 32],
            pub max_chunk_bytes: u32,
        }

        impl crate::RosMessage for BeginArchiveUpload_Response {
            const TYPE_NAME: &'static str = "deployment_interfaces/srv/BeginArchiveUpload_Response";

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

pub mod upload_interfaces {

    pub mod srv {
        /// Marker type for the `upload_interfaces/srv/UploadChunk` service.
        pub struct UploadChunk;

        impl crate::RosService for UploadChunk {
            type Request = UploadChunk_Request;
            type Response = UploadChunk_Response;
            const TYPE_NAME: &'static str = "upload_interfaces/srv/UploadChunk";
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct UploadChunk_Request {
            pub upload_token: [u8; 32],
            pub chunk_offset: u64,
            pub chunk_bytes: Vec<u8>,
        }

        impl UploadChunk_Request {
            pub const MAX_CHUNK_SIZE: u32 = 2097152;
        }

        impl crate::RosMessage for UploadChunk_Request {
            const TYPE_NAME: &'static str = "upload_interfaces/srv/UploadChunk_Request";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }

        #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
        pub struct UploadChunk_Response {
            pub success: bool,
            pub message: std::string::String,
            pub bytes_received: u64,
        }

        impl crate::RosMessage for UploadChunk_Response {
            const TYPE_NAME: &'static str = "upload_interfaces/srv/UploadChunk_Response";

            fn serialize(&self) -> Result<Vec<u8>, cdr::Error> {
                cdr::serialize::<_, _, cdr::CdrLe>(self, cdr::Infinite)
            }

            fn deserialize(bytes: &[u8]) -> Result<Self, cdr::Error> {
                cdr::deserialize(bytes)
            }
        }
    }
}
