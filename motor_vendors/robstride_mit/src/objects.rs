use motor_core::error::{MotorError, Result};
use motor_core::model::PvTLimits;

// RS00 ranges, kept as the defaults of `encode_mit_dynamic` and `decode_feedback`. Other models pack the
// same fields over their own ranges: see `encode_mit` and `decode_feedback_with_limits`.
pub const MIT_P_MIN: f32 = -12.57;
pub const MIT_P_MAX: f32 = 12.57;
pub const MIT_V_MIN: f32 = -33.0;
pub const MIT_V_MAX: f32 = 33.0;
pub const MIT_T_MIN: f32 = -14.0;
pub const MIT_T_MAX: f32 = 14.0;
pub const MIT_KP_MIN: f32 = 0.0;
pub const MIT_KP_MAX: f32 = 500.0;
pub const MIT_KD_MIN: f32 = 0.0;
pub const MIT_KD_MAX: f32 = 5.0;

pub const MODE_MIT: u8 = 0;
pub const MODE_POSITION: u8 = 1;
pub const MODE_VELOCITY: u8 = 2;

pub const PROTOCOL_PRIVATE: u8 = 0;
pub const PROTOCOL_CANOPEN: u8 = 1;
pub const PROTOCOL_MIT: u8 = 2;

pub const PARAM_READ_TYPE: u16 = 3;
pub const PARAM_WRITE_TYPE: u16 = 4;

/// Index of the run mode parameter: 0 is MIT control.
pub const PARAM_RUN_MODE: u16 = 0x7005;

/// `mode_state` of a feedback frame, on firmware that reports it.
pub const MODE_STATE_RESET: u8 = 0;
pub const MODE_STATE_CALIBRATION: u8 = 1;
pub const MODE_STATE_RUN: u8 = 2;

/// RS00 limits, the ranges of `encode_mit_dynamic` and `decode_feedback`.
pub const DEFAULT_LIMITS: PvTLimits = PvTLimits {
    p_min: MIT_P_MIN,
    p_max: MIT_P_MAX,
    v_min: MIT_V_MIN,
    v_max: MIT_V_MAX,
    t_min: MIT_T_MIN,
    t_max: MIT_T_MAX,
};

#[derive(Debug, Clone, Copy)]
pub struct MitFeedback {
    pub motor_id: u8,
    pub position_rad: f32,
    pub velocity_rad_s: f32,
    pub torque_nm: f32,
    pub mode_state: u8,
    pub has_fault: bool,
    pub has_warning: bool,
    pub winding_temp_c: f32,
}

pub fn validate_node_id(node_id: u16) -> Result<()> {
    if node_id == 0 || node_id > 127 {
        return Err(MotorError::InvalidArgument(format!(
            "invalid RobStride MIT CAN id {node_id}, expected 1..127"
        )));
    }
    Ok(())
}

/// The host ID is one byte: motors ship with 0xFD, and `set_host_id` accepts any value.
pub fn validate_host_id(host_id: u16) -> Result<()> {
    if host_id == 0 || host_id > 255 {
        return Err(MotorError::InvalidArgument(format!(
            "invalid RobStride MIT host id {host_id}, expected 1..255"
        )));
    }
    Ok(())
}

pub fn typed_id(mode_type: u16, motor_id: u16) -> u32 {
    (u32::from(mode_type & 0x7) << 8) | u32::from(motor_id & 0xFF)
}

pub fn position_cmd_id(motor_id: u16) -> u32 {
    typed_id(1, motor_id)
}

pub fn velocity_cmd_id(motor_id: u16) -> u32 {
    typed_id(2, motor_id)
}

pub fn param_read_id(motor_id: u16) -> u32 {
    typed_id(PARAM_READ_TYPE, motor_id)
}

pub fn param_write_id(motor_id: u16) -> u32 {
    typed_id(PARAM_WRITE_TYPE, motor_id)
}

pub fn float_to_uint(x: f32, x_min: f32, x_max: f32, bits: u8) -> u32 {
    let span = x_max - x_min;
    let clipped = x.clamp(x_min, x_max);
    ((clipped - x_min) * (((1u32 << bits) - 1) as f32) / span).round() as u32
}

pub fn uint_to_float(x: u32, x_min: f32, x_max: f32, bits: u8) -> f32 {
    let span = x_max - x_min;
    (x as f32) * span / (((1u32 << bits) - 1) as f32) + x_min
}

pub fn encode_enable() -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC]
}

pub fn encode_stop() -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]
}

pub fn encode_zero() -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE]
}

pub fn encode_clear_or_fault_query(cmd: u8) -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, cmd, 0xFB]
}

pub fn encode_set_mode(mode: u8) -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, mode, 0xFC]
}

pub fn encode_set_can_id(new_id: u8) -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, new_id, 0xFA]
}

pub fn encode_set_protocol(protocol: u8) -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, protocol, 0xFD]
}

pub fn encode_set_host_id(host_id: u8) -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, host_id, 0x01]
}

pub fn encode_save() -> [u8; 8] {
    [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8]
}

pub fn encode_active_report(enable: bool) -> [u8; 8] {
    [
        0xFF,
        0xFF,
        0xFF,
        0xFF,
        0xFF,
        0xFF,
        if enable { 1 } else { 0 },
        0xF9,
    ]
}

pub fn encode_mit_dynamic(pos: f32, vel: f32, kp: f32, kd: f32, tau: f32) -> [u8; 8] {
    encode_mit(pos, vel, kp, kd, tau, &DEFAULT_LIMITS)
}

/// Pack an MIT command over a model's position, velocity and torque ranges.
pub fn encode_mit(pos: f32, vel: f32, kp: f32, kd: f32, tau: f32, limits: &PvTLimits) -> [u8; 8] {
    let pos_u = float_to_uint(pos, limits.p_min, limits.p_max, 16);
    let vel_u = float_to_uint(vel, limits.v_min, limits.v_max, 12);
    let kp_u = float_to_uint(kp, MIT_KP_MIN, MIT_KP_MAX, 12);
    let kd_u = float_to_uint(kd, MIT_KD_MIN, MIT_KD_MAX, 12);
    let tau_u = float_to_uint(tau, limits.t_min, limits.t_max, 12);
    [
        ((pos_u >> 8) & 0xFF) as u8,
        (pos_u & 0xFF) as u8,
        ((vel_u >> 4) & 0xFF) as u8,
        (((vel_u & 0xF) << 4) | ((kp_u >> 8) & 0xF)) as u8,
        (kp_u & 0xFF) as u8,
        ((kd_u >> 4) & 0xFF) as u8,
        (((kd_u & 0xF) << 4) | ((tau_u >> 8) & 0xF)) as u8,
        (tau_u & 0xFF) as u8,
    ]
}

/// Whether a packed MIT command starts like a management command (enable, stop, zero, ...): those are six
/// `0xFF` bytes, then an argument and an opcode. Position, velocity and kp at the top of their ranges with kd
/// near the top of its own pack to the same six bytes, so the motor would run the command the last two
/// bytes happen to spell.
pub fn mit_collides_with_command(payload: &[u8; 8]) -> bool {
    payload[..6] == [0xFF; 6]
}

pub fn encode_position_control(pos_rad: f32, velocity_rad_s: f32) -> [u8; 8] {
    let mut out = [0u8; 8];
    out[0..4].copy_from_slice(&pos_rad.to_le_bytes());
    out[4..8].copy_from_slice(&velocity_rad_s.to_le_bytes());
    out
}

pub fn encode_velocity_control(velocity_rad_s: f32, current_limit_a: f32) -> [u8; 8] {
    let mut out = [0u8; 8];
    out[0..4].copy_from_slice(&velocity_rad_s.to_le_bytes());
    out[4..8].copy_from_slice(&current_limit_a.to_le_bytes());
    out
}

pub fn encode_param_read(index: u16) -> [u8; 8] {
    let mut out = [0u8; 8];
    out[0..2].copy_from_slice(&index.to_le_bytes());
    out
}

pub fn encode_param_write(index: u16, raw_value: [u8; 4]) -> [u8; 8] {
    let mut out = [0u8; 8];
    out[0..2].copy_from_slice(&index.to_le_bytes());
    out[4..8].copy_from_slice(&raw_value);
    out
}

pub fn decode_feedback(data: [u8; 8]) -> MitFeedback {
    decode_feedback_with_limits(data, &DEFAULT_LIMITS)
}

/// Unpack a feedback frame over a model's position, velocity and torque ranges.
pub fn decode_feedback_with_limits(data: [u8; 8], limits: &PvTLimits) -> MitFeedback {
    let pos_u = (u32::from(data[1]) << 8) | u32::from(data[2]);
    let vel_u = (u32::from(data[3]) << 4) | (u32::from(data[4]) >> 4);
    let tau_u = ((u32::from(data[4]) & 0x0F) << 8) | u32::from(data[5]);
    let temp_u = ((u16::from(data[6] & 0x0F)) << 8) | u16::from(data[7]);
    MitFeedback {
        motor_id: data[0],
        position_rad: uint_to_float(pos_u, limits.p_min, limits.p_max, 16),
        velocity_rad_s: uint_to_float(vel_u, limits.v_min, limits.v_max, 12),
        torque_nm: uint_to_float(tau_u, limits.t_min, limits.t_max, 12),
        mode_state: data[6] >> 6,
        has_fault: (data[6] & 0x20) != 0,
        has_warning: (data[6] & 0x10) != 0,
        winding_temp_c: f32::from(temp_u) / 10.0,
    }
}

pub fn decode_fault_value(data: [u8; 8]) -> u32 {
    u32::from_le_bytes([data[1], data[2], data[3], data[4]])
}

/// The fault word answering `encode_clear_or_fault_query(0x00)`: 0 means no fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultWord {
    pub word: u32,
    /// The reply was five bytes long, as only legacy firmware sends it.
    pub legacy_format: bool,
}

/// What a frame on the host ID carries. Both kinds start with the motor's ID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HostReply {
    Feedback,
    Fault(FaultWord),
}

/// Tell a fault word from feedback. The two replies carry no tag: a fault word is five bytes on legacy
/// firmware and zero-padded to eight on current firmware, and feedback is always eight bytes. Feedback whose
/// last three bytes are all zero (reset mode, no flags, 0.0 °C and a torque byte of zero) reads as a fault
/// word.
pub fn classify_host_reply(data: [u8; 8], dlc: u8) -> Option<HostReply> {
    let fault = |legacy_format| {
        Some(HostReply::Fault(FaultWord {
            word: decode_fault_value(data),
            legacy_format,
        }))
    };
    match dlc {
        5 => fault(true),
        8 if data[5..8] == [0, 0, 0] => fault(false),
        8 => Some(HostReply::Feedback),
        _ => None,
    }
}

pub fn decode_param_reply(data: [u8; 8]) -> (u16, [u8; 4]) {
    (
        u16::from_le_bytes([data[0], data[1]]),
        [data[4], data[5], data[6], data[7]],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_mit_dynamic_pack() {
        let frame = encode_mit_dynamic(0.0, 0.0, 250.0, 2.5, 0.0);
        assert_eq!(frame, [0x80, 0x00, 0x80, 0x08, 0x00, 0x80, 0x08, 0x00]);
    }

    #[test]
    fn encodes_and_decodes_over_model_limits() {
        let rs02 = PvTLimits {
            p_min: -12.57,
            p_max: 12.57,
            v_min: -44.0,
            v_max: 44.0,
            t_min: -17.0,
            t_max: 17.0,
        };
        let frame = encode_mit(0.0, 22.0, 0.0, 0.0, 8.5, &rs02);
        // Half of the positive velocity and torque ranges: three quarters of 12 bits.
        let vel_u = (u32::from(frame[2]) << 4) | (u32::from(frame[3]) >> 4);
        let tau_u = ((u32::from(frame[6]) & 0x0F) << 8) | u32::from(frame[7]);
        assert_eq!(vel_u, 3071);
        assert_eq!(tau_u, 3071);
        // The same bits mean less on an RS00.
        let rs00 = encode_mit_dynamic(0.0, 22.0, 0.0, 0.0, 8.5);
        assert_ne!(frame, rs00);

        // Feedback of the same raw fields scales with the model.
        let data = [3, 0x80, 0x00, 0xBF, 0xFB, 0xFF, 0x80, 0xFA];
        let fb = decode_feedback_with_limits(data, &rs02);
        assert!((fb.velocity_rad_s - 22.0).abs() < 0.02);
        assert!((fb.torque_nm - 8.5).abs() < 0.02);
        assert!((decode_feedback(data).velocity_rad_s - 16.5).abs() < 0.02);
    }

    #[test]
    fn mit_commands_at_the_top_of_their_ranges_collide_with_management_commands() {
        // Position, velocity and kp at their maximum, and kd in its top sixteenth.
        let colliding = encode_mit_dynamic(MIT_P_MAX, MIT_V_MAX, MIT_KP_MAX, MIT_KD_MAX, 0.0);
        assert_eq!(colliding[..6], [0xFF; 6]);
        assert!(mit_collides_with_command(&colliding));
        // With the torque at its maximum the frame is byte for byte another command.
        let as_command =
            encode_mit_dynamic(MIT_P_MAX, MIT_V_MAX, MIT_KP_MAX, MIT_KD_MAX, MIT_T_MAX);
        assert_eq!(as_command, [0xFF; 8]);
        assert!(mit_collides_with_command(&encode_enable()));
        for safe in [
            encode_mit_dynamic(MIT_P_MAX, MIT_V_MAX, MIT_KP_MAX, 4.9, MIT_T_MAX),
            encode_mit_dynamic(MIT_P_MAX, MIT_V_MAX, 499.0, MIT_KD_MAX, MIT_T_MAX),
            encode_mit_dynamic(MIT_P_MAX, 32.9, MIT_KP_MAX, MIT_KD_MAX, MIT_T_MAX),
            encode_mit_dynamic(12.56, MIT_V_MAX, MIT_KP_MAX, MIT_KD_MAX, MIT_T_MAX),
        ] {
            assert!(!mit_collides_with_command(&safe));
        }
    }

    #[test]
    fn host_id_is_one_byte() {
        assert!(validate_host_id(0xFD).is_ok());
        assert!(validate_host_id(0).is_err());
        assert!(validate_host_id(256).is_err());
    }

    #[test]
    fn classifies_host_replies() {
        // Legacy firmware answers the fault query with five bytes.
        assert_eq!(
            classify_host_reply([7, 0x01, 0x00, 0x00, 0x80, 0, 0, 0], 5),
            Some(HostReply::Fault(FaultWord {
                word: 0x8000_0001,
                legacy_format: true
            }))
        );
        // Current firmware pads the fault word to eight.
        assert_eq!(
            classify_host_reply([7, 0, 0, 0, 0, 0, 0, 0], 8),
            Some(HostReply::Fault(FaultWord {
                word: 0,
                legacy_format: false
            }))
        );
        assert_eq!(
            classify_host_reply([7, 0x80, 0x00, 0x80, 0x08, 0x00, 0x80, 0xFA], 8),
            Some(HostReply::Feedback)
        );
        assert_eq!(classify_host_reply([7, 0, 0, 0, 0, 0, 0, 0], 3), None);
    }

    #[test]
    fn decodes_feedback_pack() {
        let data = [7, 0x80, 0x00, 0x80, 0x08, 0x00, 0x80, 0xFA];
        let fb = decode_feedback(data);
        assert_eq!(fb.motor_id, 7);
        assert_eq!(fb.mode_state, 2);
        assert!((fb.position_rad).abs() < 0.001);
        assert!((fb.velocity_rad_s).abs() < 0.02);
        assert!((fb.torque_nm).abs() < 0.02);
        assert!((fb.winding_temp_c - 25.0).abs() < 0.01);
    }
}
