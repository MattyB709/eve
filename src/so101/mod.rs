extern crate alloc;
use crate::sts3215::{ServoError, Sts3215};
use alloc::vec::Vec;

const DEFAULT_BAUDRATE: u32 = 1_000_000;
const DEFAULT_TIMEOUT: u64 = 5000;

pub enum So101Error {
    ServoError(ServoError),
    Other(String),
}

pub struct So101 {
    servo_controller: Sts3215,
}

impl So101 {
    pub fn new(port_name: &str) -> Result<Self, So101Error> {
        let servo_controller = Sts3215::new(port_name, DEFAULT_BAUDRATE, DEFAULT_TIMEOUT)
            .map_err(|e| So101Error::Other(format!("Failed to initialize Sts3215: {}", e)))?;
        Ok(So101 {
            servo_controller: servo_controller,
        })
    }

    pub fn execute_joint_deltas(&mut self, joint_deltas: Vec<f32>) -> Result<(), So101Error> {
        Ok(())
    }

    pub fn execute_cartesian_deltas(
        &mut self,
        cartesian_deltas: Vec<f32>,
    ) -> Result<(), So101Error> {
        Ok(())
    }

    pub fn read_positions(&mut self) -> Result<Vec<f32>, So101Error> {
        Ok(vec![])
    }

    pub fn write_positions(&mut self, positions: Vec<f32>) -> Result<(), So101Error> {
        Ok(())
    }
}
