extern crate alloc;
use crate::sts3215::{ServoError, Sts3215};
use alloc::vec::Vec;
use nalgebra::{Vector3, Matrix3, Matrix4};
use urdf_rs;

const DEFAULT_BAUDRATE: u32 = 1_000_000;
const DEFAULT_TIMEOUT: u64 = 5000;

#[derive(Debug)]
pub enum So101Error {
    ServoError(ServoError),
    Other(String),
}

#[derive(Clone, Copy, Default)]
pub struct ScrewAxis {
    omega: Vector3<f32>,
    v: Vector3<f32>,
}

pub struct So101 {
    servo_controller: Option<Sts3215>,
    screw_axes: [ScrewAxis; 5],
}

impl So101 {
    pub fn new(urdf_path: &str) -> Result<Self, So101Error> {
        Ok(So101 {
            servo_controller: None,
            screw_axes: So101::construct_screw_axes_from_urdf(urdf_path)?,
        })
    }

    pub fn set_servo_controller(&mut self, port_name: &str) -> Result<(), So101Error> {
        let servo_controller = Sts3215::new(port_name, DEFAULT_BAUDRATE, DEFAULT_TIMEOUT)
            .map_err(|e| So101Error::Other(format!("Failed to initialize Sts3215: {}", e)))?;
        self.servo_controller = Some(servo_controller);
        Ok(())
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

    fn construct_screw_axes_from_urdf(path: &str) -> Result<[ScrewAxis; 5], So101Error> {
        let robot_urdf = urdf_rs::read_file(path).expect("error reading urdf"); // TODO improve error handling
        let joints = &robot_urdf.joints;
        let joint_names = [
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
        ];
        let mut t = Matrix4::<f32>::identity();
        let mut axes = [ScrewAxis::default(); 5];
        // construct all screw axes
        for (i, joint_name) in joint_names.iter().enumerate() {
            let joint = joints
                .iter()
                .find(|j| j.name == *joint_name)
                .unwrap_or_else(|| panic!("could not find joint {joint_name}"));
            
            let [x, y, z] = joint.axis.xyz.0;
            let axis_joint = Vector3::new(x as f32, y as f32, z as f32);
            
            let r = t.fixed_view::<3,3>(0, 0);
            let omega = r * axis_joint;

            let [x, y, z] = joint.origin.xyz.0;
            let [r, p, y] = joint.origin.rpy.0;
            
            let p_joint = Vector3::new(x as f32, y as f32, z as f32);
            let r_joint = rpy_to_rotation_matrix(r as f32, p as f32, y as f32);

            let mut t_joint = Matrix4::<f32>::identity();
            t_joint.fixed_view_mut::<3, 3>(0, 0).copy_from(&r_joint);
            t_joint.fixed_view_mut::<3, 1>(0, 3).copy_from(&p_joint);

            t = t * t_joint;

            let q = t.fixed_view::<3, 1>(0,3);
            let v = -omega.cross(&q);
            axes[i] = ScrewAxis{omega, v};
            
        }
        Ok(axes)
    }
}

fn rpy_to_rotation_matrix(roll: f32, pitch: f32, yaw: f32) -> Matrix3<f32> {
    let (cos_r, sin_r) = roll.sin_cos();
    let (cos_p, sin_p) = pitch.sin_cos();
    let (cos_y, sin_y) = yaw.sin_cos();

    let roll_r = Matrix3::<f32>::new(
        1.0, 0.0, 0.0, 
        0.0, cos_r, -sin_r,
        0.0, sin_r, cos_r
    );
    let pitch_r = Matrix3::<f32>::new(
        cos_p, 0.0, -sin_p, 
        0.0, 0.0, 0.0,
        sin_p, 0.0, cos_p
    );
    let yaw_r = Matrix3::<f32>::new(
        cos_y, -sin_y, 0.0, 
        sin_y, cos_y, 0.0,
        0.0, 0.0, 0.0
    );
    yaw_r * pitch_r * roll_r
}