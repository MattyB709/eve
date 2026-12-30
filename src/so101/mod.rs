extern crate alloc;
use crate::sts3215::{ServoError, Sts3215};
use alloc::vec::Vec;
use nalgebra::{Matrix3, Matrix4, Vector3};
use urdf_rs;

const DEFAULT_BAUDRATE: u32 = 1_000_000;
const DEFAULT_TIMEOUT: u64 = 5000;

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

    pub fn read_positions(&mut self) -> Result<Vec<f64>, So101Error> {
        Ok(vec![])
    }

    pub fn write_positions(&mut self, positions: Vec<f64>) -> Result<(), So101Error> {
        Ok(())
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
    use std::f64::consts::{FRAC_PI_2, PI};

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
