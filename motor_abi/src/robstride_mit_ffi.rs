use super::*;

/// Ask a RobStride MIT motor for its fault word, without waiting and without clearing faults. The reply is
/// read with `motor_handle_robstride_mit_get_fault`.
#[unsafe(no_mangle)]
pub extern "C" fn motor_handle_robstride_mit_request_fault(motor: *mut MotorHandle) -> i32 {
    ffi_wrap_motor!(motor, |motor: &MotorHandleInner| {
        match motor {
            MotorHandleInner::RobstrideMit(m) => m.request_fault().map_err(|e| e.to_string()),
            _ => Err("robstride_mit_request_fault requires a RobStride MIT motor".to_string()),
        }
    })
}

/// Read the latest fault word a RobStride MIT motor sent, how long ago it arrived and how many it has sent.
/// `out_has_value` is 0 until the first one arrives. `out_legacy_format` is 1 when the reply was five bytes
/// long, as only legacy firmware sends it.
#[unsafe(no_mangle)]
pub extern "C" fn motor_handle_robstride_mit_get_fault(
    motor: *mut MotorHandle,
    out_has_value: *mut u8,
    out_fault_word: *mut u32,
    out_age_ns: *mut u64,
    out_sequence: *mut u64,
    out_legacy_format: *mut u8,
) -> i32 {
    if out_has_value.is_null()
        || out_fault_word.is_null()
        || out_age_ns.is_null()
        || out_sequence.is_null()
        || out_legacy_format.is_null()
    {
        set_last_error("output pointer is null");
        return -1;
    }
    let motor = lock_motor_inner!(motor, "motor is null");
    let MotorHandleInner::RobstrideMit(m) = &*motor else {
        set_last_error("robstride_mit_get_fault requires a RobStride MIT motor");
        return -1;
    };
    let snapshot = m.latest_fault_snapshot();
    unsafe {
        *out_has_value = u8::from(snapshot.is_some());
        *out_fault_word = snapshot.as_ref().map_or(0, |s| s.state.word);
        *out_legacy_format = snapshot
            .as_ref()
            .map_or(0, |s| u8::from(s.state.legacy_format));
        *out_age_ns = snapshot
            .as_ref()
            .map_or(0, |s| s.age().as_nanos().min(u128::from(u64::MAX)) as u64);
        *out_sequence = snapshot.as_ref().map_or(0, |s| s.sequence);
    }
    0
}

/// Read a RobStride MIT motor's run mode (0 is MIT). `out_has_value` is 0 when the motor does not answer
/// within `timeout_ms`: legacy firmware has no parameter access, and reports neither its run mode nor, in
/// its feedback's status code, whether its drive is enabled.
#[unsafe(no_mangle)]
pub extern "C" fn motor_handle_robstride_mit_get_run_mode(
    motor: *mut MotorHandle,
    timeout_ms: u32,
    out_has_value: *mut u8,
    out_run_mode: *mut u8,
) -> i32 {
    if out_has_value.is_null() || out_run_mode.is_null() {
        set_last_error("output pointer is null");
        return -1;
    }
    let motor = lock_motor_inner!(motor, "motor is null");
    let MotorHandleInner::RobstrideMit(m) = &*motor else {
        set_last_error("robstride_mit_get_run_mode requires a RobStride MIT motor");
        return -1;
    };
    match m.read_run_mode(Duration::from_millis(u64::from(timeout_ms))) {
        Ok(run_mode) => {
            unsafe {
                *out_has_value = u8::from(run_mode.is_some());
                *out_run_mode = run_mode.unwrap_or(0);
            }
            0
        }
        Err(error) => {
            set_last_error(error.to_string());
            -1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor_control_ffi::motor_handle_send_mit;
    use crate::state_ffi::motor_handle_get_state_snapshot;
    use motor_core::bus::CanFrame;
    use motor_core::device::MotorDevice;
    use motor_core::model::PvTLimits;
    use motor_core::test_support::MockBus;
    use motor_vendor_robstride_mit::{encode_clear_or_fault_query, encode_mit, model_limits};

    const HOST_ID: u16 = 0xFD;

    fn handle(motor_id: u16, model: &str) -> (Arc<MockBus>, Arc<RobstrideMitMotor>, MotorHandle) {
        let bus = Arc::new(MockBus::new());
        let motor =
            Arc::new(RobstrideMitMotor::new(motor_id, HOST_ID, model, bus.clone()).expect("motor"));
        let handle = MotorHandle {
            inner: Mutex::new(MotorHandleInner::RobstrideMit(motor.clone())),
        };
        (bus, motor, handle)
    }

    fn host_frame(data: [u8; 8], dlc: u8) -> CanFrame {
        CanFrame {
            arbitration_id: u32::from(HOST_ID),
            data,
            dlc,
            is_extended: false,
            is_rx: true,
        }
    }

    #[test]
    fn send_mit_packs_over_the_model_ranges_without_waiting() {
        let (bus, _motor, mut handle) = handle(2, "rs-02");
        assert_eq!(
            motor_handle_send_mit(&mut handle, 1.0, -2.0, 30.0, 1.5, 3.0),
            0
        );
        let (pmax, vmax, tmax) = model_limits("rs-02").expect("limits");
        let limits = PvTLimits {
            p_min: -pmax,
            p_max: pmax,
            v_min: -vmax,
            v_max: vmax,
            t_min: -tmax,
            t_max: tmax,
        };
        let sent = bus.sent.lock().expect("sent");
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0].arbitration_id, 2);
        assert_eq!(sent[0].data, encode_mit(1.0, -2.0, 30.0, 1.5, 3.0, &limits));
    }

    #[test]
    fn send_mit_rejects_nan() {
        let (bus, _motor, mut handle) = handle(2, "rs-02");
        assert_eq!(
            motor_handle_send_mit(&mut handle, f32::NAN, 0.0, 0.0, 0.0, 0.0),
            -1
        );
        assert!(bus.sent.lock().expect("sent").is_empty());
    }

    #[test]
    fn state_snapshot_reports_mode_fault_flag_and_host_id() {
        let (_bus, motor, mut handle) = handle(7, "rs-00");
        // Run mode with the fault flag set.
        motor
            .process_feedback_frame(host_frame([7, 0x80, 0x00, 0x80, 0x08, 0x00, 0xA0, 0xFA], 8))
            .expect("feedback");
        let mut state = MotorState::default();
        let mut metadata = MotorStateMetadata::default();
        assert_eq!(
            motor_handle_get_state_snapshot(&mut handle, &mut state, &mut metadata),
            0
        );
        assert_eq!(state.has_value, 1);
        assert_eq!(state.can_id, 7);
        assert_eq!(state.arbitration_id, u32::from(HOST_ID));
        assert_eq!(state.status_code, 2);
        assert_eq!(state.fault_code, 1);
        assert!(state.pos.abs() < 1e-3);
        assert_eq!(metadata.feedback_sequence, 1);
    }

    #[test]
    fn fault_word_is_requested_and_read_without_clearing() {
        let (bus, motor, mut handle) = handle(7, "rs-00");
        let (mut has, mut word, mut age, mut sequence, mut legacy) = (9u8, 9u32, 9u64, 9u64, 9u8);
        assert_eq!(
            motor_handle_robstride_mit_get_fault(
                &mut handle,
                &mut has,
                &mut word,
                &mut age,
                &mut sequence,
                &mut legacy
            ),
            0
        );
        assert_eq!((has, word, sequence, legacy), (0, 0, 0, 0));

        assert_eq!(motor_handle_robstride_mit_request_fault(&mut handle), 0);
        assert_eq!(
            bus.sent.lock().expect("sent")[0].data,
            encode_clear_or_fault_query(0x00)
        );
        // Legacy firmware answers with five bytes.
        motor
            .process_feedback_frame(host_frame([7, 0x02, 0, 0, 0, 0, 0, 0], 5))
            .expect("fault word");
        assert_eq!(
            motor_handle_robstride_mit_get_fault(
                &mut handle,
                &mut has,
                &mut word,
                &mut age,
                &mut sequence,
                &mut legacy
            ),
            0
        );
        assert_eq!((has, word, sequence, legacy), (1, 2, 1, 1));
        // Current firmware pads the fault word to eight bytes.
        motor
            .process_feedback_frame(host_frame([7, 0x02, 0, 0, 0, 0, 0, 0], 8))
            .expect("fault word");
        assert_eq!(
            motor_handle_robstride_mit_get_fault(
                &mut handle,
                &mut has,
                &mut word,
                &mut age,
                &mut sequence,
                &mut legacy
            ),
            0
        );
        assert_eq!((has, word, sequence, legacy), (1, 2, 2, 0));
    }

    #[test]
    fn state_reports_the_warning_flag_and_the_winding_temperature() {
        let (_bus, motor, mut handle) = handle(7, "rs-00");
        let mut state = MotorState::default();
        let mut metadata = MotorStateMetadata::default();
        // Run mode with the flags in bits 5 (fault) and 4 (warning), and 56.2 °C in the low 12 bits.
        for (flags, fault_code) in [(0x80u8, 0u8), (0x90, 2), (0xA0, 1), (0xB0, 3)] {
            motor
                .process_feedback_frame(host_frame(
                    [7, 0x80, 0x00, 0x80, 0x08, 0x00, flags | 0x02, 0x32],
                    8,
                ))
                .expect("feedback");
            assert_eq!(
                motor_handle_get_state_snapshot(&mut handle, &mut state, &mut metadata),
                0
            );
            assert_eq!((state.status_code, state.fault_code), (2, fault_code));
            assert!((state.t_rotor - 56.2).abs() < 1e-4);
            assert_eq!(state.t_mos, 0.0);
        }
    }

    #[test]
    fn an_mit_command_that_packs_to_a_management_command_fails_and_sends_nothing() {
        let (bus, _motor, mut handle) = handle(2, "rs-02");
        assert_eq!(
            motor_handle_send_mit(&mut handle, 12.57, 44.0, 500.0, 5.0, 17.0),
            -1
        );
        assert!(bus.sent.lock().expect("sent").is_empty());
        assert_eq!(
            motor_handle_send_mit(&mut handle, 12.57, 44.0, 500.0, 4.9, 17.0),
            0
        );
        assert_eq!(bus.sent.lock().expect("sent").len(), 1);
    }

    #[test]
    fn run_mode_has_no_value_when_legacy_firmware_does_not_answer() {
        let (_bus, _motor, mut handle) = handle(7, "rs-00");
        let (mut has, mut run_mode) = (9u8, 9u8);
        assert_eq!(
            motor_handle_robstride_mit_get_run_mode(&mut handle, 5, &mut has, &mut run_mode),
            0
        );
        assert_eq!((has, run_mode), (0, 0));
    }

    #[test]
    fn robstride_mit_calls_reject_other_vendors() {
        let motor =
            Arc::new(RobstrideMotor::new(2, 0xFD, "rs-00", Arc::new(MockBus::new())).unwrap());
        let mut handle = MotorHandle {
            inner: Mutex::new(MotorHandleInner::Robstride(motor)),
        };
        assert_eq!(motor_handle_robstride_mit_request_fault(&mut handle), -1);
        let (mut has, mut run_mode) = (0u8, 0u8);
        assert_eq!(
            motor_handle_robstride_mit_get_run_mode(&mut handle, 5, &mut has, &mut run_mode),
            -1
        );
    }
}
