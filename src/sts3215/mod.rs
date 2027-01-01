use bitflags::bitflags;
use serialport::TTYPort;
use std::io::{self, Read, Write};
use std::result::Result;

// This file follows the protocol outlined here: https://roar-qutrc.github.io/systems/st3215-protocol.html

const BROADCAST_ID: u8 = 0xFE;
const PING_INSTR: u8 = 0x2;
const READ_INSTR: u8 = 0x2;
const WRITE_INSTR: u8 = 0x3;
const SYNC_READ_INSTR: u8 = 0x82;
const SYNC_WRITE_INSTR: u8 = 0x83;

pub struct Sts3215 {
    port: TTYPort,
}

#[derive(Debug)]
pub struct PingResponse {
    pub id: u8,
    pub working_condition: u8,
}

#[derive(Debug)]
pub struct ReadResponse {
    pub id: u8,
    pub working_condition: u8,
    pub data: u16,
}

#[derive(Debug)]
pub struct WriteResponse {
    id: u8,
    working_condition: u8,
}

#[derive(Debug)]
pub enum ServoError {
    Io(io::Error),
    PacketTooLong,
    InvalidParameters,
    InvalidResponse,
    ServoStatusError(StatusErrorFlags),
}

// these are the error flags that can be returned in the error byte of a response packet. This isn't documented super well in the English manual but the sdk
// uses these bits
bitflags! {
    #[derive(Debug)]
    pub struct StatusErrorFlags: u8 {
        const VOLTAGE_ERROR = 0b00000001;
        const ANGLE_LIMIT_ERROR = 0b00000010;
        const OVERHEATING_ERROR = 0b00000100;
        const OVERELECTRIC_ERROR = 0b00001000;
        const OVERLOAD_ERROR = 0b00010000;
    }
}

pub enum Sts3215MemoryTableRegister {
    Id,
    Baudrate,
    CurrentLocation,
    OperationMode,
    TargetLocation,
    CurrentVoltage,
    PositionCorrection,
    EepromLock,
    TorqueSwitch,
}

impl Sts3215MemoryTableRegister {
    fn address(&self) -> u8 {
        match self {
            Sts3215MemoryTableRegister::Id => 0x5,
            Sts3215MemoryTableRegister::Baudrate => 0x6,
            Sts3215MemoryTableRegister::OperationMode => 0x21,
            Sts3215MemoryTableRegister::CurrentLocation => 0x38,
            Sts3215MemoryTableRegister::TargetLocation => 0x2A,
            Sts3215MemoryTableRegister::CurrentVoltage => 0x3E,
            Sts3215MemoryTableRegister::PositionCorrection => 0x1F,
            Sts3215MemoryTableRegister::EepromLock => 0x37,
            Sts3215MemoryTableRegister::EepromLock => 0x28,
        }
    }

    fn size(&self) -> u8 {
        match self {
            Sts3215MemoryTableRegister::Id => 1,
            Sts3215MemoryTableRegister::Baudrate => 1,
            Sts3215MemoryTableRegister::OperationMode => 1,
            Sts3215MemoryTableRegister::CurrentLocation => 2,
            Sts3215MemoryTableRegister::TargetLocation => 2,
            Sts3215MemoryTableRegister::CurrentVoltage => 1,
            Sts3215MemoryTableRegister::PositionCorrection => 2,
            Sts3215MemoryTableRegister::EepromLock => 1,
            Sts3215MemoryTableRegister::TorqueSwitch => 1,
        }
    }
}

impl Sts3215 {
    // defualt baud rate for this servo should be 1_000_000
    pub fn new(port_name: &str, baud_rate: u32, timeout: u64) -> io::Result<Self> {
        let port_build = serialport::new(port_name, baud_rate)
            .timeout(std::time::Duration::from_millis(timeout));
        let port = TTYPort::open(&port_build)?;
        Ok(Sts3215 { port })
    }

    fn serial_send(&mut self, buffer: Vec<u8>) -> Result<(), ServoError> {
        let mut formatted_buffer = vec![0xff, 0xff];
        let check_sum: u8 = !(buffer.iter().fold(0, |acc, x| acc.wrapping_add(*x)));
        formatted_buffer.extend(buffer);
        formatted_buffer.push(check_sum);
        self.port
            .write_all(formatted_buffer.as_slice())
            .map_err(ServoError::Io)?;
        Ok(())
    }

    fn serial_recv(&mut self) -> Result<Vec<u8>, ServoError> {
        let mut recv_buffer = vec![0; 4];

        self.port
            .read_exact(&mut recv_buffer)
            .map_err(ServoError::Io)?;

        // check header
        if recv_buffer[0] != 0xff || recv_buffer[1] != 0xff {
            return Err(ServoError::InvalidResponse);
        }

        let id = recv_buffer[2];
        let length = recv_buffer[3];
        let mut buffer_rest = vec![0; length as usize];
        self.port
            .read_exact(&mut buffer_rest)
            .map_err(ServoError::Io)?;

        // A response must contain at least a status byte and checksum.
        if length < 2 {
            return Err(ServoError::InvalidResponse);
        }

        let error = buffer_rest[0];

        // checksum is calculated using id, length, instruction, and parameters, with a negation
        let mut calculated_check_sum = buffer_rest[..buffer_rest.len() - 1]
            .iter()
            .fold(0u8, |acc, x| acc.wrapping_add(*x));
        calculated_check_sum = !calculated_check_sum.wrapping_add(id).wrapping_add(length);
        if calculated_check_sum != buffer_rest[buffer_rest.len() - 1] {
            return Err(ServoError::InvalidResponse);
        }

        if error != 0 {
            let servo_status_error = StatusErrorFlags::from_bits_retain(error);
            return Err(ServoError::ServoStatusError(servo_status_error));
        }

        recv_buffer.extend(buffer_rest);
        Ok(recv_buffer)
    }
    // this function should be able to send any command to the servo and return the raw response buffer, plus handle error checking and checksum verification
    fn serial_send_and_recv(&mut self, buffer: Vec<u8>) -> Result<Vec<u8>, ServoError> {
        let id = buffer[0];
        self.serial_send(buffer)?;
        if id == BROADCAST_ID {
            // For broadcast messages, we don't expect a response
            return Ok(Vec::new());
        }
        self.serial_recv()
    }

    pub fn ping(&mut self, id: u8) -> Result<PingResponse, ServoError> {
        let buffer = self.serial_send_and_recv(vec![id, 0x02, PING_INSTR])?;

        Ok(PingResponse {
            id: buffer[2],
            working_condition: buffer[4],
        })
    }

    // todo: this should be able to read multiple registers at once and return a vector
    pub fn read(
        &mut self,
        id: u8,
        register: Sts3215MemoryTableRegister,
    ) -> Result<ReadResponse, ServoError> {
        let buffer = self.serial_send_and_recv(vec![
            id,
            0x4,
            READ_INSTR,
            register.address(),
            register.size(),
        ])?;

        assert_eq!(buffer[3], register.size() + 2); // checking that effective data length is correct
        let output = if register.size() == 1 {
            buffer[5] as u16
        } else {
            u16::from_le_bytes(buffer[5..7].try_into().unwrap())
        };

        Ok(ReadResponse {
            id: buffer[2],
            working_condition: buffer[4],
            data: output,
        })
    }

    pub fn write(
        &mut self,
        id: u8,
        register: Sts3215MemoryTableRegister,
        data: Vec<u8>,
    ) -> Result<WriteResponse, ServoError> {
        let mut bytes = vec![id, data.len() as u8 + 3, WRITE_INSTR, register.address()];
        for byte in data {
            bytes.push(byte);
        }
        let buffer = self.serial_send_and_recv(bytes)?;

        Ok(WriteResponse {
            id: buffer[2],
            working_condition: buffer[4],
        })
    }

    // write to multiple servos at a time at a specified register.
    pub fn write_sync(
        &mut self,
        ids: Vec<u8>,
        register: Sts3215MemoryTableRegister,
        data: Vec<Vec<u8>>,
    ) -> Result<(), ServoError> {
        if ids.is_empty() || ids.len() != data.len() {
            return Err(ServoError::InvalidParameters);
        }

        let message_length = data[0].len();
        if message_length == 0 || data.iter().any(|bytes| bytes.len() != message_length) {
            return Err(ServoError::InvalidParameters);
        }

        let num_packets = ids.len();
        let total_length = (message_length + 1) * num_packets + 4; // see formula in sts3215 manual
        let total_length = u8::try_from(total_length).map_err(|_| ServoError::PacketTooLong)?;
        let mut buf = vec![
            BROADCAST_ID,
            total_length,
            SYNC_WRITE_INSTR,
            register.address(),
            message_length as u8,
        ];
        for i in 0..ids.len() {
            buf.push(ids[i]);
            buf.extend_from_slice(&data[i])
        }
        self.serial_send_and_recv(buf)?;
        Ok(())
    }

    // read a register value from multiple servos. Returns the last error found, if any
    pub fn read_sync(
        &mut self,
        ids: Vec<u8>,
        register: Sts3215MemoryTableRegister,
    ) -> Result<Vec<ReadResponse>, ServoError> {
        let num_packets = ids.len();
        let length = u8::try_from(num_packets + 4).map_err(|_| ServoError::PacketTooLong)?;
        if ids.is_empty()
            || ids
                .iter()
                .enumerate()
                .any(|(index, id)| *id >= BROADCAST_ID || ids[..index].contains(id))
        {
            return Err(ServoError::InvalidParameters);
        }

        let mut buf = vec![
            BROADCAST_ID,
            length,
            SYNC_READ_INSTR,
            register.address(),
            register.size(),
        ];
        buf.extend_from_slice(&ids);
        self.serial_send(buf)?;
        let mut caught_error = None;
        let mut read_responses = Vec::with_capacity(num_packets);
        // Keep receiving after errors so later replies do not become the next command's reply.
        for id in ids {
            match self.serial_recv() {
                Ok(buf) => {
                    if buf[2] != id || buf[3] != register.size() + 2 {
                        caught_error = Some(ServoError::InvalidResponse);
                        continue;
                    }

                    let data = if register.size() == 1 {
                        u16::from(buf[5])
                    } else {
                        u16::from_le_bytes([buf[5], buf[6]])
                    };
                    read_responses.push(ReadResponse {
                        id: buf[2],
                        working_condition: buf[4],
                        data,
                    });
                }
                Err(error) => caught_error = Some(error),
            }
        }

        match caught_error {
            Some(error) => Err(error),
            None => Ok(read_responses),
        }
    }
}
