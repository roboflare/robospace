//! Device models: DM motors, HIPNUC IMU, battery.

pub mod battery;
pub mod dm_motor;
pub mod hipnuc_imu;

pub use battery::{Battery, BatteryConfig, BatteryReading};
pub use dm_motor::{
    DmError, DmFeedback, DmLimits, DmModel, DmMotor, MitCommand, decode_feedback, encode_mit,
};
pub use hipnuc_imu::{Hi81, HipnucParser, crc16};
