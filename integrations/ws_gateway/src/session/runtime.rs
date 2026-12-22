use crate::model::{ActiveCommand, ControllerHandle, MotorHandle};
use crate::session::TWO_PI;
use motor_vendor_damiao::{
    register_info as damiao_register_info, RegisterDataType as DamiaoRegisterDataType,
};
use motor_vendor_hexfellow::{
    MitTarget as HexfellowMitTarget, PosVelTarget as HexfellowPosVelTarget,
};
use motor_vendor_robstride::{
    parameter_info, ParameterDataType, ParameterValue as RobstrideParameterValue,
};
use serde_json::{json, Value};
use std::time::Duration;

use super::SessionCtx;

impl SessionCtx {
    pub(crate) fn apply_active(&self) -> Result<(), String> {
        match self.motor.as_ref() {
            Some(MotorHandle::Damiao(motor)) => match self.active.as_ref() {
                Some(ActiveCommand::Mit {
                    pos,
                    vel,
                    kp,
                    kd,
                    tau,
                }) => motor
                    .send_cmd_mit(*pos, *vel, *kp, *kd, *tau)
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::PosVel { pos, vlim }) => motor
                    .send_cmd_pos_vel(*pos, *vlim)
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::PosVelAcc { .. }) => {
                    Err("pos_vel_acc is not supported for damiao".to_string())
                }
                Some(ActiveCommand::Torque { .. }) => {
                    Err("torque is not supported for damiao".to_string())
                }
                Some(ActiveCommand::Vel { vel }) => {
                    motor.send_cmd_vel(*vel).map_err(|e| e.to_string())
                }
                Some(ActiveCommand::ForcePos { pos, vlim, ratio }) => motor
                    .send_cmd_force_pos(*pos, *vlim, *ratio)
                    .map_err(|e| e.to_string()),
                None => Ok(()),
            },
            Some(MotorHandle::Hexfellow(motor)) => match self.active.as_ref() {
                Some(ActiveCommand::Mit {
                    pos,
                    vel,
                    kp,
                    kd,
                    tau,
                }) => motor
                    .command_mit(
                        HexfellowMitTarget {
                            position_rev: *pos / TWO_PI,
                            velocity_rev_s: *vel / TWO_PI,
                            torque_nm: *tau,
                            kp: kp.clamp(0.0, u16::MAX as f32).round() as u16,
                            kd: kd.clamp(0.0, u16::MAX as f32).round() as u16,
                            limit_permille: 1000,
                        },
                        Duration::from_millis(300),
                    )
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::PosVel { pos, vlim }) => motor
                    .command_pos_vel(
                        HexfellowPosVelTarget {
                            position_rev: *pos / TWO_PI,
                            velocity_rev_s: *vlim / TWO_PI,
                        },
                        Duration::from_millis(300),
                    )
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::Vel { .. })
                | Some(ActiveCommand::ForcePos { .. })
                | Some(ActiveCommand::PosVelAcc { .. })
                | Some(ActiveCommand::Torque { .. }) => Err(
                    "vel/force_pos/pos_vel_acc/torque are not supported for hexfellow".to_string(),
                ),
                None => Ok(()),
            },
            Some(MotorHandle::Hightorque(motor)) => match self.active.as_ref() {
                // Converged (2026-09-29): everything goes through the vendor
                // crate. MIT = the `0x18000|id` bit-packed frame; vel =
                // `07 07`; pos_vel = `07 35` coordinated (previously
                // rejected, now aligned with ABI/Python); pos_vel_acc =
                // `07 2d` trapezoid; force_pos has no protocol counterpart.
                Some(ActiveCommand::Mit {
                    pos,
                    vel,
                    kp,
                    kd,
                    tau,
                }) => motor
                    .send_cmd_mit(*pos, *vel, *kp, *kd, *tau)
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::Vel { vel }) => {
                    motor.send_cmd_vel(*vel).map_err(|e| e.to_string())
                }
                Some(ActiveCommand::PosVel { pos, vlim }) => motor
                    .send_cmd_pos_vel(*pos, *vlim)
                    .map_err(|e| e.to_string()),
                // Trapezoid control (07 2d, firmware v4.6.0+): wired in after
                // the vendor primitive convergence.
                Some(ActiveCommand::PosVelAcc { pos, vlim, acc }) => motor
                    .send_cmd_pos_vel_acc(*pos, *vlim, *acc)
                    .map_err(|e| e.to_string()),
                // Torque mode (05 13): target torque Nm, vendor primitive
                // (model coeff compensation).
                Some(ActiveCommand::Torque { tau }) => {
                    motor.send_cmd_torque(*tau).map_err(|e| e.to_string())
                }
                Some(ActiveCommand::ForcePos { .. }) => {
                    Err("force_pos is not supported for hightorque".to_string())
                }
                None => Ok(()),
            },
            Some(MotorHandle::Huayi(motor)) => match self.active.as_ref() {
                // Unified SI units; the vendor converts rad->Rev, kp/kd via
                // the 2003h scale factor, torque via the cached 6076h peak.
                // Mode handshake (6060h + 6061h verify) is inside the vendor
                // send methods and cached after the first call.
                // MIT replays take the compressed RPDO4 one-frame path
                // (§5.2; remap + range reads cached in the motor handle) —
                // the ticker re-sends at loop rate, so the slow five-write
                // SDO path here would flood the bus. Out-of-range gains or
                // remap failures fall back to the SDO path (the initial op
                // already warned if the compressed path is unavailable).
                Some(ActiveCommand::Mit {
                    pos,
                    vel,
                    kp,
                    kd,
                    tau,
                }) => {
                    let args = (*pos, *vel, *kp, *kd, *tau);
                    motor
                        .send_mit_compressed(
                            args.0,
                            args.1,
                            args.2,
                            args.3,
                            args.4,
                            Duration::from_millis(300),
                        )
                        .or_else(|_| {
                            motor.send_mit(
                                args.0,
                                args.1,
                                args.2,
                                args.3,
                                args.4,
                                Duration::from_millis(300),
                            )
                        })
                        .map_err(|e| e.to_string())
                }
                Some(ActiveCommand::PosVel { pos, vlim }) => motor
                    .send_pos_vel(*pos, *vlim, Duration::from_millis(300))
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::Vel { vel }) => motor
                    .send_vel(*vel, Duration::from_millis(300))
                    .map_err(|e| e.to_string()),
                // Torque mode (6060h=4, 6071h permille of 6076h peak): Huayi
                // has a real standalone torque-target command.
                Some(ActiveCommand::Torque { tau }) => motor
                    .send_torque(*tau, Duration::from_millis(300))
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::PosVelAcc { .. }) => {
                    Err("pos_vel_acc is not supported for huayi".to_string())
                }
                Some(ActiveCommand::ForcePos { .. }) => {
                    Err("force_pos is not supported for huayi".to_string())
                }
                None => Ok(()),
            },
            Some(MotorHandle::Myactuator(motor)) => match self.active.as_ref() {
                Some(ActiveCommand::Vel { vel }) => motor
                    .send_velocity_setpoint(vel.to_degrees())
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::Mit { .. })
                | Some(ActiveCommand::PosVel { .. })
                | Some(ActiveCommand::PosVelAcc { .. })
                | Some(ActiveCommand::Torque { .. })
                | Some(ActiveCommand::ForcePos { .. }) => {
                    Err("active command not supported for myactuator".to_string())
                }
                None => Ok(()),
            },
            Some(MotorHandle::Robstride(motor)) => match self.active.as_ref() {
                Some(ActiveCommand::Mit {
                    pos,
                    vel,
                    kp,
                    kd,
                    tau,
                }) => motor
                    .send_cmd_mit(*pos, *vel, *kp, *kd, *tau)
                    .map_err(|e| e.to_string()),
                Some(ActiveCommand::Vel { vel }) => {
                    motor.set_velocity_target(*vel).map_err(|e| e.to_string())
                }
                Some(ActiveCommand::PosVel { pos, vlim }) => {
                    let speed = vlim.abs();
                    if speed.is_finite() && speed > 0.0 {
                        motor
                            .write_parameter(0x7024, RobstrideParameterValue::F32(speed))
                            .map_err(|e| e.to_string())?;
                    }
                    motor
                        .write_parameter(0x7016, RobstrideParameterValue::F32(*pos))
                        .map_err(|e| e.to_string())
                }
                Some(ActiveCommand::PosVelAcc { .. }) => {
                    Err("pos_vel_acc is not supported for robstride".to_string())
                }
                Some(ActiveCommand::Torque { .. }) => {
                    Err("torque is not supported for robstride".to_string())
                }
                Some(ActiveCommand::ForcePos { .. }) => {
                    Err("force_pos is not supported for robstride".to_string())
                }
                None => Ok(()),
            },
            None => Err("motor not connected".to_string()),
        }
    }

    pub(crate) fn build_state_snapshot(&self) -> Result<Value, String> {
        match (&self.controller, &self.motor) {
            (Some(ControllerHandle::Damiao(_)), Some(MotorHandle::Damiao(motor))) => {
                if let Some(s) = motor
                    .request_fresh_state(Duration::from_millis(120))
                    .map_err(|e| e.to_string())?
                {
                    Ok(json!({
                        "vendor": "damiao",
                        "has_value": true,
                        "motor_id": self.target.motor_id,
                        "feedback_id": self.target.feedback_id,
                        "model": self.target.model,
                        "can_id": s.can_id,
                        "arbitration_id": s.arbitration_id,
                        "status_code": s.status_code,
                        "status_name": s.status_name,
                        "pos": s.pos,
                        "vel": s.vel,
                        "torq": s.torq,
                        "t_mos": s.t_mos,
                        "t_rotor": s.t_rotor,
                    }))
                } else {
                    Ok(json!({"vendor":"damiao","has_value": false}))
                }
            }
            (Some(ControllerHandle::Hexfellow(_)), Some(MotorHandle::Hexfellow(motor))) => {
                match motor.query_status(Duration::from_millis(200)) {
                    Ok(s) => Ok(json!({
                        "vendor": "hexfellow",
                        "has_value": true,
                        "mode_display": s.mode_display,
                        "statusword": s.statusword,
                        "pos": s.position_rev * TWO_PI,
                        "vel": s.velocity_rev_s * TWO_PI,
                        "torq": s.torque_permille as f32 / 1000.0,
                        "status_code": s.heartbeat_state.unwrap_or(0),
                    })),
                    Err(_) => Ok(json!({"vendor":"hexfellow","has_value": false})),
                }
            }
            (Some(ControllerHandle::Hightorque(_)), Some(MotorHandle::Hightorque(motor))) => {
                // Converged (2026-09-29): the 17 01 query, wait, decode, and
                // physical-value conversion all go through the vendor (with
                // torque coeff compensation), replacing the earlier
                // hand-written wait+raw conversion (the torque offset ÷100
                // and the always-0 status bugs went away with it).
                let _ = motor.request_fresh_state(Duration::from_millis(120));
                if let Some(s) = motor.latest_state() {
                    Ok(json!({
                        "vendor": "hightorque",
                        "has_value": true,
                        "motor_id": self.target.motor_id,
                        "can_id": s.can_id,
                        "arbitration_id": s.arbitration_id,
                        "status_code": s.status_code,
                        "fault_code": s.fault_code,
                        "pos": s.pos,
                        "vel": s.vel,
                        "torq": s.torq,
                        "t_mos": s.t_mos,
                        "t_rotor": s.t_rotor,
                    }))
                } else {
                    Ok(json!({"vendor":"hightorque","has_value": false}))
                }
            }
            (Some(ControllerHandle::Huayi(ctrl)), Some(MotorHandle::Huayi(motor))) => {
                // TPDO stream (when active) keeps the cache fresh on the
                // background receive thread; otherwise fall back to the
                // blocking SDO query_status (which also refreshes the cache).
                let _ = ctrl.poll_feedback_once();
                let state = motor
                    .latest_state()
                    .or_else(|| motor.query_status(Duration::from_millis(200)).ok());
                match state {
                    Some(s) => Ok(json!({
                        "vendor": "huayi",
                        "has_value": true,
                        "motor_id": self.target.motor_id,
                        "mode_display": s.mode_display,
                        "mode_name": huayi_mode_name(s.mode_display),
                        "statusword": s.statusword,
                        "status_code": s.statusword,
                        "status_name": motor_canopen::cia402::decode_statusword(s.statusword).as_str(),
                        "error_code": s.error_code,
                        "pos": s.pos_rad,
                        "vel": s.vel_rad_s,
                        "torq": s.torque_nm,
                        "t_driver": s.t_driver_c,
                        "t_motor": s.t_motor_c,
                    })),
                    None => Ok(json!({"vendor":"huayi","has_value": false})),
                }
            }
            (Some(ControllerHandle::Myactuator(ctrl)), Some(MotorHandle::Myactuator(motor))) => {
                let _ = motor.request_status();
                let _ = motor.request_multi_turn_angle();
                let _ = ctrl.poll_feedback_once();
                if let Some(s) = motor.latest_state() {
                    Ok(json!({
                        "vendor":"myactuator",
                        "has_value": true,
                        "arbitration_id": s.arbitration_id,
                        "status_code": s.command,
                        "pos": s.shaft_angle_deg.to_radians(),
                        "vel": s.speed_dps.to_radians(),
                        "torq": s.current_a,
                        "t_mos": s.temperature_c,
                    }))
                } else {
                    Ok(json!({"vendor":"myactuator","has_value": false}))
                }
            }
            (Some(ControllerHandle::Robstride(ctrl)), Some(MotorHandle::Robstride(motor))) => {
                ctrl.poll_feedback_once().map_err(|e| e.to_string())?;
                if let Some(s) = motor.latest_state() {
                    let status_name = match s.mode_state {
                        0 => "DISABLED",
                        1 => "CALI",
                        2 => "ENABLED",
                        _ => "UNKNOWN",
                    };
                    let fault_report = motor.latest_fault_report().map(|f| {
                        json!({
                            "fault_raw": f.fault_raw,
                            "warning_raw": f.warning_raw,
                            "faults": {
                                "phase_a_overcurrent": f.faults.phase_a_overcurrent,
                                "stall_overload": f.faults.stall_overload,
                                "position_init_fault": f.faults.position_init_fault,
                                "hardware_id_fault": f.faults.hardware_id_fault,
                                "encoder_uncalibrated": f.faults.encoder_uncalibrated,
                                "phase_c_overcurrent": f.faults.phase_c_overcurrent,
                                "phase_b_overcurrent": f.faults.phase_b_overcurrent,
                                "overvoltage": f.faults.overvoltage,
                                "undervoltage": f.faults.undervoltage,
                                "driver_fault": f.faults.driver_fault,
                                "overtemperature": f.faults.overtemperature
                            },
                            "warnings": {
                                "overtemperature_warning": f.warnings.overtemperature_warning
                            }
                        })
                    });
                    Ok(json!({
                        "vendor": "robstride",
                        "has_value": true,
                        "arbitration_id": s.arbitration_id,
                        "device_id": s.device_id,
                        "status_code": s.mode_state,
                        "status_name": status_name,
                        "pos": s.position,
                        "vel": s.velocity,
                        "torq": s.torque,
                        "t_mos": s.temperature_c,
                        "flags": {
                            "uncalibrated": s.uncalibrated,
                            "stall": s.stall,
                            "magnetic_encoder_fault": s.magnetic_encoder_fault,
                            "overtemperature": s.overtemperature,
                            "overcurrent": s.overcurrent,
                            "undervoltage": s.undervoltage
                        },
                        "fault_report": fault_report
                    }))
                } else {
                    Ok(json!({"vendor":"robstride","has_value": false}))
                }
            }
            _ => Err("motor not connected".to_string()),
        }
    }

    pub(crate) fn build_param_snapshot(
        &self,
        params: &[u16],
        timeout_ms: u64,
    ) -> Result<Value, String> {
        match self.motor.as_ref() {
            Some(MotorHandle::Damiao(_)) => self.build_damiao_param_snapshot(params, timeout_ms),
            Some(MotorHandle::Robstride(_)) => {
                self.build_robstride_param_snapshot(params, timeout_ms)
            }
            Some(_) => Err("param stream is supported for damiao and robstride".to_string()),
            None => Err("motor not connected".to_string()),
        }
    }

    fn build_robstride_param_snapshot(
        &self,
        params: &[u16],
        timeout_ms: u64,
    ) -> Result<Value, String> {
        let motor = match self.motor.as_ref() {
            Some(MotorHandle::Robstride(motor)) => motor,
            Some(_) => return Err("robstride param stream requires vendor=robstride".to_string()),
            None => return Err("motor not connected".to_string()),
        };
        let timeout = Duration::from_millis(timeout_ms.max(1));
        let mut values = serde_json::Map::new();
        let mut details = Vec::new();

        for param_id in params {
            let info = parameter_info(*param_id);
            let name = info.map(|x| x.name).unwrap_or("unknown").to_string();
            let value_key = info
                .map(|x| x.name.to_string())
                .unwrap_or_else(|| format!("0x{param_id:04X}"));
            let ty = info.map(|x| x.data_type);
            match motor.get_parameter(*param_id, timeout) {
                Ok(value) => {
                    let value_json = robstride_param_value_json(value);
                    values.insert(value_key, value_json.clone());
                    details.push(json!({
                        "param_id": *param_id,
                        "name": name,
                        "type": ty.map(robstride_param_type_name).unwrap_or("u32"),
                        "value": value_json,
                        "ok": true
                    }));
                }
                Err(err) => {
                    details.push(json!({
                        "param_id": *param_id,
                        "name": name,
                        "type": ty.map(robstride_param_type_name).unwrap_or("unknown"),
                        "ok": false,
                        "error": err.to_string()
                    }));
                }
            }
        }

        Ok(json!({
            "vendor": "robstride",
            "motor_id": self.target.motor_id,
            "feedback_id": self.target.feedback_id,
            "model": self.target.model,
            "values": values,
            "params": details
        }))
    }

    fn build_damiao_param_snapshot(
        &self,
        params: &[u16],
        timeout_ms: u64,
    ) -> Result<Value, String> {
        let motor = match self.motor.as_ref() {
            Some(MotorHandle::Damiao(motor)) => motor,
            Some(_) => return Err("damiao param stream requires vendor=damiao".to_string()),
            None => return Err("motor not connected".to_string()),
        };
        let timeout = Duration::from_millis(timeout_ms.max(1));
        let mut values = serde_json::Map::new();
        let mut details = Vec::new();

        for param_id in params {
            let rid = *param_id as u8;
            let info = damiao_register_info(rid);
            let name = info.map(|x| x.variable).unwrap_or("unknown").to_string();
            let value_key = info
                .map(|x| x.variable.to_string())
                .unwrap_or_else(|| format!("rid_{rid}"));
            let ty = info.map(|x| x.data_type);
            let result = match ty {
                Some(DamiaoRegisterDataType::UInt32) => motor
                    .get_register_u32(rid, timeout)
                    .map(|v| json!(v))
                    .map_err(|e| e.to_string()),
                Some(DamiaoRegisterDataType::Float) => motor
                    .get_register_f32(rid, timeout)
                    .map(|v| json!(v))
                    .map_err(|e| e.to_string()),
                None => Err(format!("unknown damiao register rid {rid}")),
            };
            match result {
                Ok(value_json) => {
                    values.insert(value_key, value_json.clone());
                    details.push(json!({
                        "rid": rid,
                        "name": name,
                        "type": ty.map(damiao_register_type_name).unwrap_or("unknown"),
                        "value": value_json,
                        "ok": true
                    }));
                }
                Err(err) => {
                    details.push(json!({
                        "rid": rid,
                        "name": name,
                        "type": ty.map(damiao_register_type_name).unwrap_or("unknown"),
                        "ok": false,
                        "error": err
                    }));
                }
            }
        }

        Ok(json!({
            "vendor": "damiao",
            "motor_id": self.target.motor_id,
            "feedback_id": self.target.feedback_id,
            "model": self.target.model,
            "values": values,
            "params": details
        }))
    }
}

fn damiao_register_type_name(ty: DamiaoRegisterDataType) -> &'static str {
    match ty {
        DamiaoRegisterDataType::UInt32 => "u32",
        DamiaoRegisterDataType::Float => "f32",
    }
}

/// Huayi `6061h` mode-of-operation display number -> unified mode label
/// (inverse of the `ensure_mode` string parse in register.rs). Unknown
/// numbers map to "unknown" so the UI never renders a bare integer.
fn huayi_mode_name(mode_display: i8) -> &'static str {
    match mode_display {
        1 => "pos_vel",
        3 => "vel",
        4 => "torque",
        5 => "mit",
        _ => "unknown",
    }
}

fn robstride_param_type_name(ty: ParameterDataType) -> &'static str {
    match ty {
        ParameterDataType::Int8 => "i8",
        ParameterDataType::UInt8 => "u8",
        ParameterDataType::UInt16 => "u16",
        ParameterDataType::UInt32 => "u32",
        ParameterDataType::Float32 => "f32",
    }
}

fn robstride_param_value_json(value: RobstrideParameterValue) -> Value {
    match value {
        RobstrideParameterValue::I8(v) => json!(v),
        RobstrideParameterValue::U8(v) => json!(v),
        RobstrideParameterValue::U16(v) => json!(v),
        RobstrideParameterValue::U32(v) => json!(v),
        RobstrideParameterValue::F32(v) => json!(v),
    }
}

#[cfg(test)]
mod tests {
    use super::huayi_mode_name;

    #[test]
    fn huayi_mode_name_covers_the_display_numbers() {
        // inverse of the ensure_mode string parse (register.rs)
        assert_eq!(huayi_mode_name(1), "pos_vel");
        assert_eq!(huayi_mode_name(3), "vel");
        assert_eq!(huayi_mode_name(4), "torque");
        assert_eq!(huayi_mode_name(5), "mit");
        assert_eq!(huayi_mode_name(-1), "unknown");
        assert_eq!(huayi_mode_name(0), "unknown");
    }

    #[test]
    fn statusword_decodes_via_shared_cia402_table() {
        // 0x0237 = Operation Enabled per DS402; 0x0008 = Fault
        assert_eq!(
            motor_canopen::cia402::decode_statusword(0x0237).as_str(),
            "operation_enabled"
        );
        assert_eq!(
            motor_canopen::cia402::decode_statusword(0x0008).as_str(),
            "fault"
        );
    }
}
