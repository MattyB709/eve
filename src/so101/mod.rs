extern crate alloc;
use crate::sts3215::*;
use alloc::vec::Vec;
use nalgebra::{Matrix3, Matrix4, Vector3};
use urdf_rs;

const DEFAULT_BAUDRATE: u32 = 1_000_000;
const DEFAULT_TIMEOUT: u64 = 5000;
const SERVO_IDS: [u8; 6] = [1, 2, 3, 4, 5, 6];

#[derive(Debug)]
pub enum So101Error {
    ServoError(ServoError),
    Other(String),
}

#[derive(Clone, Copy, Default, Debug)]
pub struct ScrewAxis {
    omega: Vector3<f64>,
    v: Vector3<f64>,
}

pub struct So101 {
    pub(crate) servo_controller: Option<Sts3215>,
    pub(crate) screw_axes: [ScrewAxis; 5],
    pub(crate) gripper_base: Matrix4<f64>,
}

impl So101 {
    pub fn new(urdf_path: &str) -> Result<Self, So101Error> {
        let (screw_axes, gripper_base) = So101::construct_screw_axes_from_urdf(urdf_path)?;
        Ok(So101 {
            servo_controller: None,
            screw_axes,
            gripper_base,
        })
    }

    pub fn set_servo_controller(&mut self, port_name: &str) -> Result<(), So101Error> {
        let servo_controller = Sts3215::new(port_name, DEFAULT_BAUDRATE, DEFAULT_TIMEOUT)
            .map_err(|e| So101Error::Other(format!("Failed to initialize Sts3215: {}", e)))?;
        self.servo_controller = Some(servo_controller);
        Ok(())
    }

    pub fn execute_joint_deltas(&mut self, joint_deltas: Vec<f64>) -> Result<(), So101Error> {
        Ok(())
    }

    pub fn execute_cartesian_deltas(
        &mut self,
        cartesian_deltas: Vec<f64>,
    ) -> Result<(), So101Error> {
        Ok(())
    }

    /// Reads nonnegative position ticks for servo IDs 1 through 6.
    /// Negative servo positions cannot be represented as u16 and return an error.
    pub fn read_positions(&mut self) -> Result<Vec<u16>, So101Error> {
        let servo_controller = self
            .servo_controller
            .as_mut()
            .ok_or_else(|| So101Error::Other("No servo controller configured".into()))?;
        let responses = servo_controller
            .read_sync(
                SERVO_IDS.to_vec(),
                Sts3215MemoryTableRegister::CurrentLocation,
            )
            .map_err(So101Error::ServoError)?;
        responses
            .into_iter()
            .map(|response| {
                let magnitude = response.data & 0x7fff;
                if response.data & 0x8000 != 0 && magnitude != 0 {
                    return Err(So101Error::Other(format!(
                        "Servo {} reported a negative position (-{} ticks), which cannot be represented as u16",
                        response.id, magnitude
                    )));
                }
                Ok(magnitude)
            })
            .collect()
    }

    /// Writes six nonnegative position values (0..=32767) to servo IDs 1 through 6.
    pub fn write_positions(&mut self, positions: Vec<u16>) -> Result<(), So101Error> {
        if positions.len() != SERVO_IDS.len() || positions.iter().any(|&position| position > 0x7fff)
        {
            return Err(So101Error::ServoError(ServoError::InvalidParameters));
        }
        let servo_controller = self
            .servo_controller
            .as_mut()
            .ok_or_else(|| So101Error::Other("No servo controller configured".into()))?;
        // A nonnegative sign-magnitude value has the same bits as its Rust u16 value.
        let data = positions
            .into_iter()
            .map(|position| position.to_le_bytes().to_vec())
            .collect();
        servo_controller
            .write_sync(
                SERVO_IDS.to_vec(),
                Sts3215MemoryTableRegister::TargetLocation,
                data,
            )
            .map_err(So101Error::ServoError)
    }

    // returns all screw axes from so101 urdf and the gripper's base pose, used as M in the PoE formula
    fn construct_screw_axes_from_urdf(
        path: &str,
    ) -> Result<([ScrewAxis; 5], Matrix4<f64>), So101Error> {
        let robot_urdf = urdf_rs::read_file(path).expect("error reading urdf"); // TODO improve error handling
        let joints = &robot_urdf.joints;
        let joint_names = [
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
        ];
        let mut t = Matrix4::<f64>::identity();
        let mut axes = [ScrewAxis::default(); 5];
        // construct all screw axes
        for (i, joint_name) in joint_names.iter().enumerate() {
            let joint = joints
                .iter()
                .find(|j| j.name == *joint_name)
                .unwrap_or_else(|| panic!("could not find joint {joint_name}"));

            let [x, y, z] = joint.origin.xyz.0;
            let [roll, pitch, yaw] = joint.origin.rpy.0;

            let t_joint = get_transformation_matrix(x, y, z, roll, pitch, yaw);

            t *= t_joint;

            let [x_axis, y_axis, z_axis] = joint.axis.xyz.0;
            let axis_joint = Vector3::new(x_axis, y_axis, z_axis);

            let r = t.fixed_view::<3, 3>(0, 0);
            let omega = r * axis_joint;

            let q = t.fixed_view::<3, 1>(0, 3);
            let v = -omega.cross(&q);
            axes[i] = ScrewAxis { omega, v };
        }

        let gripper = joints
            .iter()
            .find(|joint| joint.name == "gripper")
            .unwrap_or_else(|| panic!("could not find joint gripper"));
        let [x, y, z] = gripper.origin.xyz.0;
        let [roll, pitch, yaw] = gripper.origin.rpy.0;
        t *= get_transformation_matrix(x, y, z, roll, pitch, yaw);

        Ok((axes, t))
    }

    // get the final pose of the gripper given all joint angles. Joint angles are given in order from shoulder to wrist rotator.
    pub fn forward_kinematics(&self, joint_angles: [f64; 5]) -> Matrix4<f64> {
        let exponential_screws =
            exponentiate_screw_axes(&self.screw_axes.to_vec(), &joint_angles.to_vec());
        let mut pose = Matrix4::<f64>::identity();
        for exponential in exponential_screws {
            pose *= exponential;
        }
        pose *= self.gripper_base;
        pose
    }

    /// Makes the current pose read as 2048 ticks on all six servos.
    /// Call with torque disabled and the arm held stationary.
    pub fn reset_servo_zeros(&mut self) -> Result<(), So101Error> {
        let servo_controller = self
            .servo_controller
            .as_mut()
            .ok_or_else(|| So101Error::Other("No servo controller configured".into()))?;
        let positions = servo_controller
            .read_sync(
                SERVO_IDS.to_vec(),
                Sts3215MemoryTableRegister::CurrentLocation,
            )
            .map_err(So101Error::ServoError)?;
        let corrections = servo_controller
            .read_sync(
                SERVO_IDS.to_vec(),
                Sts3215MemoryTableRegister::PositionCorrection,
            )
            .map_err(So101Error::ServoError)?;
        let mut new_corrections = Vec::with_capacity(SERVO_IDS.len());
        for (position, correction) in positions.into_iter().zip(corrections) {
            new_corrections.push(
                centered_position_correction(position.data, correction.data)
                    .map_err(So101Error::ServoError)?
                    .to_vec(),
            );
        }

        // unlock the EEPROM memory, then write the new position corrections
        let write_result = servo_controller
            .write_sync(
                SERVO_IDS.to_vec(),
                Sts3215MemoryTableRegister::EepromLock,
                vec![vec![0]; SERVO_IDS.len()],
            )
            .and_then(|()| {
                servo_controller.write_sync(
                    SERVO_IDS.to_vec(),
                    Sts3215MemoryTableRegister::PositionCorrection,
                    new_corrections,
                )
            });
        // Attempt to relock even when unlocking or writing the correction fails.
        let lock_result = servo_controller.write_sync(
            SERVO_IDS.to_vec(),
            Sts3215MemoryTableRegister::EepromLock,
            vec![vec![1]; SERVO_IDS.len()],
        );
        write_result
            .and(lock_result)
            .map_err(So101Error::ServoError)
    }

    pub fn enable_torque(&mut self) -> Result<(), So101Error> {
        self.servo_controller
            .as_mut()
            .expect("no servo controller configured".into())
            .write_sync(
                SERVO_IDS.to_vec(),
                Sts3215MemoryTableRegister::TorqueSwitch,
                vec![vec![1]; SERVO_IDS.len()],
            )
            .map_err(So101Error::ServoError);
        Ok(())
    }

    pub fn disable_torque(&mut self) -> Result<(), So101Error> {
        self.servo_controller
            .as_mut()
            .expect("no servo controller configured".into())
            .write_sync(
                SERVO_IDS.to_vec(),
                Sts3215MemoryTableRegister::TorqueSwitch,
                vec![vec![0]; SERVO_IDS.len()],
            )
            .map_err(So101Error::ServoError);
        Ok(())
    }
}

// find the new position correction for a given position
fn centered_position_correction(position: u16, correction: u16) -> Result<[u8; 2], ServoError> {
    // Present position uses bit 15 for its sign; correction uses bit 11.
    let position_magnitude = i32::from(position & 0x7fff);
    let position = if position & 0x8000 != 0 {
        -position_magnitude
    } else {
        position_magnitude
    };
    let correction_magnitude = i32::from(correction & 0x07ff);
    let correction = if correction & 0x0800 != 0 {
        -correction_magnitude
    } else {
        correction_magnitude
    };

    // Feetech reports position = magnetic position - correction.
    let magnetic_position = (position + correction).rem_euclid(4096);
    let new_correction = magnetic_position - 2048;
    let magnitude = new_correction.unsigned_abs();
    if magnitude > 0x07ff {
        return Err(ServoError::InvalidParameters);
    }
    let encoded = magnitude as u16 | if new_correction < 0 { 0x0800 } else { 0 };
    Ok(encoded.to_le_bytes())
}

fn get_transformation_matrix(
    x: f64,
    y: f64,
    z: f64,
    roll: f64,
    pitch: f64,
    yaw: f64,
) -> Matrix4<f64> {
    let p_joint = Vector3::new(x, y, z);
    let r_joint = rpy_to_rotation_matrix(roll, pitch, yaw);

    let mut t_joint = Matrix4::<f64>::identity();
    t_joint.fixed_view_mut::<3, 3>(0, 0).copy_from(&r_joint);
    t_joint.fixed_view_mut::<3, 1>(0, 3).copy_from(&p_joint);
    t_joint
}

fn rpy_to_rotation_matrix(roll: f64, pitch: f64, yaw: f64) -> Matrix3<f64> {
    let (sin_r, cos_r) = roll.sin_cos();
    let (sin_p, cos_p) = pitch.sin_cos();
    let (sin_y, cos_y) = yaw.sin_cos();

    let roll_r = Matrix3::<f64>::new(1.0, 0.0, 0.0, 0.0, cos_r, -sin_r, 0.0, sin_r, cos_r);
    let pitch_r = Matrix3::<f64>::new(cos_p, 0.0, sin_p, 0.0, 1.0, 0.0, -sin_p, 0.0, cos_p);
    let yaw_r = Matrix3::<f64>::new(cos_y, -sin_y, 0.0, sin_y, cos_y, 0.0, 0.0, 0.0, 1.0);
    yaw_r * pitch_r * roll_r
}

// Implementation of screw exponential coordinates to SE(3) matrices, following conventions from Modern Robotics.
// Assumes ||w|| = 1
fn exponentiate_screw_axes(screws: &Vec<ScrewAxis>, thetas: &Vec<f64>) -> Vec<Matrix4<f64>> {
    assert!(screws.len() == thetas.len());
    let mut exponentials = Vec::new();
    for i in 0..screws.len() {
        let screw = screws[i];
        let theta = thetas[i];
        let (sin, cos) = theta.sin_cos();
        let x = screw.omega.x;
        let y = screw.omega.y;
        let z = screw.omega.z;
        let skew_omega = Matrix3::new(0.0, -z, y, z, 0.0, -x, -y, x, 0.0);
        let skew_omega_squared = skew_omega * skew_omega;
        let omega_exponential =
            Matrix3::<f64>::identity() + skew_omega * sin + skew_omega_squared * (1.0 - cos);
        let g_theta = Matrix3::<f64>::identity() * theta
            + skew_omega * (1.0 - cos)
            + skew_omega_squared * (theta - sin);
        let mut exponential_screw = Matrix4::<f64>::identity();
        exponential_screw
            .fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&omega_exponential);
        exponential_screw
            .fixed_view_mut::<3, 1>(0, 3)
            .copy_from(&(g_theta * screw.v));
        exponentials.push(exponential_screw);
    }
    exponentials
}

#[cfg(test)]
mod tests {
    use super::*;
    use serialport::{SerialPort, TTYPort};
    use std::f64::consts::{FRAC_PI_2, PI};
    use std::io::{Read, Write};
    use std::time::Duration;

    fn packet(body: &[u8]) -> Vec<u8> {
        let mut packet = vec![0xff, 0xff];
        packet.extend_from_slice(body);
        packet.push(!body.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte)));
        packet
    }

    fn position_replies(positions: [u16; 6]) -> Vec<u8> {
        SERVO_IDS
            .iter()
            .zip(positions)
            .flat_map(|(&id, value)| {
                let [low, high] = value.to_le_bytes();
                packet(&[id, 4, 0, low, high])
            })
            .collect()
    }

    fn with_servo_transactions(
        transactions: Vec<(Vec<u8>, Vec<u8>)>,
        check: impl FnOnce(&mut So101),
    ) {
        let (mut peer, port) = TTYPort::pair().unwrap();
        peer.set_timeout(Duration::from_secs(1)).unwrap();
        let _peer_guard = peer.try_clone().unwrap();
        let port_name = port.name().unwrap();
        drop(port);
        let mut robot = So101 {
            servo_controller: Some(Sts3215::new(&port_name, 1_000_000, 1000).unwrap()),
            screw_axes: [ScrewAxis::default(); 5],
            gripper_base: Matrix4::identity(),
        };
        let worker = std::thread::spawn(move || {
            for (expected, replies) in transactions {
                let mut request = vec![0; expected.len()];
                peer.read_exact(&mut request).unwrap();
                assert_eq!(request, expected);
                peer.write_all(&replies).unwrap();
            }
        });
        check(&mut robot);
        worker.join().unwrap();
    }

    #[test]
    fn positions_are_read_and_written_as_rust_u16_values() {
        let transactions = vec![
            (
                packet(&[0xfe, 10, 0x82, 0x38, 2, 1, 2, 3, 4, 5, 6]),
                position_replies([0, 1, 2048, 4095, 0x7fff, 0x8000]),
            ),
            (
                packet(&[
                    0xfe, 22, 0x83, 0x2a, 2, 1, 0, 0, 2, 1, 0, 3, 0, 8, 4, 0xff, 0x0f, 5, 0xff,
                    0x7f, 6, 0, 0,
                ]),
                vec![],
            ),
        ];
        with_servo_transactions(transactions, |robot| {
            let positions = robot.read_positions().unwrap();
            assert_eq!(positions, vec![0, 1, 2048, 4095, 32767, 0]);
            robot.write_positions(positions).unwrap();
        });
    }

    #[test]
    fn negative_positions_cannot_be_read_as_u16() {
        with_servo_transactions(
            vec![(
                packet(&[0xfe, 10, 0x82, 0x38, 2, 1, 2, 3, 4, 5, 6]),
                position_replies([0, 1, 2048, 4095, 0x8064, 0]),
            )],
            |robot| {
                assert!(
                    matches!(robot.read_positions(), Err(So101Error::Other(message))
                if message.contains("Servo 5") && message.contains("-100"))
                );
            },
        );
    }

    #[test]
    fn write_positions_rejects_wrong_counts_and_unrepresentable_values() {
        with_servo_transactions(vec![], |robot| {
            for positions in [
                vec![],
                vec![0; 5],
                vec![0; 7],
                vec![0x8000; 6],
                vec![u16::MAX; 6],
            ] {
                assert!(matches!(
                    robot.write_positions(positions),
                    Err(So101Error::ServoError(ServoError::InvalidParameters))
                ));
            }
        });
    }

    #[test]
    fn correction_payload_uses_signed_magnitude_and_little_endian_bytes() {
        for (position, old_correction, expected) in [
            (2048, 0, [0, 0]),
            (2148, 0, [0x64, 0]),
            (1948, 0, [0x64, 0x08]),
            (4095, 0, [0xff, 0x07]),
            (1, 0, [0xff, 0x0f]),
            (2048, 100, [0x64, 0]),
            (2048, 0x0864, [0x64, 0x08]),
            (2300, 0x0864, [0x98, 0]),
            (1800, 100, [0x94, 0x08]),
            (0x8064, 50, [0xce, 0x07]),
            (4000, 200, [0x98, 0x0f]),
        ] {
            assert_eq!(
                centered_position_correction(position, old_correction).unwrap(),
                expected,
                "position: {position}, old correction: {old_correction:#06x}"
            );
        }
    }

    #[test]
    fn unrepresentable_correction_is_rejected() {
        assert!(matches!(
            centered_position_correction(0, 0),
            Err(ServoError::InvalidParameters)
        ));
    }

    #[test]
    fn reset_servo_zeros_writes_each_correction_and_relocks_eeprom() {
        let positions: [u16; 6] = [2148, 1948, 2048, 4095, 1, 0x8064];
        let corrections: [u16; 6] = [0, 0, 100, 0, 0, 50];
        let position_replies: Vec<_> = SERVO_IDS
            .iter()
            .zip(positions)
            .flat_map(|(&id, value)| {
                let [low, high] = value.to_le_bytes();
                packet(&[id, 4, 0, low, high])
            })
            .collect();
        let correction_replies: Vec<_> = SERVO_IDS
            .iter()
            .zip(corrections)
            .flat_map(|(&id, value)| {
                let [low, high] = value.to_le_bytes();
                packet(&[id, 4, 0, low, high])
            })
            .collect();
        let transactions = vec![
            (
                packet(&[0xfe, 10, 0x82, 0x38, 2, 1, 2, 3, 4, 5, 6]),
                position_replies,
            ),
            (
                packet(&[0xfe, 10, 0x82, 0x1f, 2, 1, 2, 3, 4, 5, 6]),
                correction_replies,
            ),
            (
                packet(&[0xfe, 16, 0x83, 0x37, 1, 1, 0, 2, 0, 3, 0, 4, 0, 5, 0, 6, 0]),
                vec![],
            ),
            (
                packet(&[
                    0xfe, 22, 0x83, 0x1f, 2, 1, 0x64, 0, 2, 0x64, 0x08, 3, 0x64, 0, 4, 0xff, 0x07,
                    5, 0xff, 0x0f, 6, 0xce, 0x07,
                ]),
                vec![],
            ),
            (
                packet(&[0xfe, 16, 0x83, 0x37, 1, 1, 1, 2, 1, 3, 1, 4, 1, 5, 1, 6, 1]),
                vec![],
            ),
        ];
        with_servo_transactions(transactions, |robot| {
            robot.reset_servo_zeros().unwrap();
        });
    }

    fn joint_angle_cases() -> Vec<[f64; 5]> {
        let mut cases = vec![
            [0.0; 5],
            [0.2, -0.4, 0.6, -0.3, 0.5],
            [-0.5, 0.3, -0.2, 0.7, -0.4],
            [1e-8, -2e-8, 3e-8, -4e-8, 5e-8],
            [0.0, 5.0, 0.0, 11.0, PI],
        ];
        for joint in 0..5 {
            for angle in [-0.7, 0.7] {
                let mut thetas = [0.0; 5];
                thetas[joint] = angle;
                cases.push(thetas);
            }
        }
        cases
    }

    #[test]
    fn inspect_screw_axes() {
        let path = "./assets/so101_new_calib.urdf";
        let so101 = So101::new(path).expect("failed");
        for screw in so101.screw_axes.iter() {
            println!("screw: {:?}", screw);
        }
    }

    #[test]
    fn rpy_test() {
        for [roll, pitch, yaw] in [
            [0.0; 3],
            [FRAC_PI_2, 0.0, 0.0],
            [0.0, FRAC_PI_2, 0.0],
            [0.0, 0.0, FRAC_PI_2],
            [0.2, -0.4, 0.6],
            [-0.5, 0.3, -0.7],
            [PI, 0.0, -PI],
        ] {
            let expected = nalgebra::Rotation3::from_euler_angles(roll, pitch, yaw);
            let actual = rpy_to_rotation_matrix(roll, pitch, yaw);
            assert!(
                actual
                    .iter()
                    .zip(expected.matrix().iter())
                    .all(|(a, b)| (a - b).abs() <= 1e-9),
                "RPY matrices differ for [{roll}, {pitch}, {yaw}]:\nexpected: {expected}\nactual: {actual}"
            );
        }
    }

    #[test]
    fn inspect_screw_exponentials() {
        let path = "./assets/so101_new_calib.urdf";
        let so101 = So101::new(path).expect("failed");
        let screws = &so101.screw_axes;
        let thetas = vec![0.0, PI, 0.0, -PI, 0.0];
        let screw_matrices = exponentiate_screw_axes(&screws.to_vec(), &thetas);
        for screw in screw_matrices {
            println!("{}", screw);
        }
    }

    #[test]
    fn inspect_fk() {
        let path = "./assets/so101_new_calib.urdf";
        let so101 = So101::new(path).expect("failed");
        let thetas = [0.0, PI, 0.0, -PI, 0.0];
        let final_pose = so101.forward_kinematics(thetas);
        println!("{final_pose}");
    }

    #[test]
    fn compare_fk_impls() {
        let path = "./assets/so101_new_calib.urdf";
        let so101 = So101::new(path).expect("failed");
        let joint_names = [
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
            "gripper",
        ];

        let urdf = urdf_rs::read_file(path).expect("failed to read file");
        for thetas in joint_angle_cases() {
            let mut t = nalgebra::IsometryMatrix3::<f64>::identity();
            for (i, joint_name) in joint_names.iter().enumerate() {
                let joint = urdf
                    .joints
                    .iter()
                    .find(|joint| joint.name == *joint_name)
                    .unwrap_or_else(|| panic!("could not find joint {joint_name}"));

                let [x, y, z] = joint.origin.xyz.0;
                let [roll, pitch, yaw] = joint.origin.rpy.0;
                let r = nalgebra::Rotation3::from_euler_angles(roll, pitch, yaw);
                let p = nalgebra::Translation3::new(x, y, z);

                t *= nalgebra::IsometryMatrix3::from_parts(p, r);

                // Include the gripper origin while keeping its opening angle at zero.
                if let Some(&theta) = thetas.get(i) {
                    let [x_axis, y_axis, z_axis] = joint.axis.xyz.0;
                    let axis_joint =
                        nalgebra::Unit::new_normalize(Vector3::new(x_axis, y_axis, z_axis));
                    let r = nalgebra::Rotation3::from_axis_angle(&axis_joint, theta);
                    t *= nalgebra::IsometryMatrix3::from_parts(
                        nalgebra::Translation3::identity(),
                        r,
                    );
                }
            }
            let expected = t.to_homogeneous();
            let actual = so101.forward_kinematics(thetas);

            assert!(
                expected
                    .iter()
                    .zip(actual.iter())
                    .all(|(a, b)| (a - b).abs() <= 1e-9),
                "FK matrices differ for {thetas:?}:\nexpected: {expected}\nactual: {actual}"
            );
        }
    }

    #[test]
    fn determinant_is_one() {
        let path = "./assets/so101_new_calib.urdf";
        let so101 = So101::new(path).expect("failed");
        for thetas in joint_angle_cases() {
            let pose = so101.forward_kinematics(thetas);
            let determinant = pose.determinant();
            assert!(
                (determinant - 1.0).abs() < 1e-6,
                "FK determinant differs from one for {thetas:?}: {determinant}"
            );
        }
    }

    #[test]
    fn rotation_is_orthogonal() {
        let path = "./assets/so101_new_calib.urdf";
        let so101 = So101::new(path).expect("failed");
        let identity = Matrix3::<f64>::identity();
        for thetas in joint_angle_cases() {
            let pose = so101.forward_kinematics(thetas);
            let rotation = pose.fixed_view::<3, 3>(0, 0);
            let gram = rotation.transpose() * rotation;
            assert!(
                gram.iter()
                    .zip(identity.iter())
                    .all(|(a, b)| (a - b).abs() <= 1e-9),
                "FK rotation is not orthogonal for {thetas:?}:\nR^T R: {gram}"
            );
        }
    }
}
