use crate::objects::*;
use motor_core::bus::{CanBus, CanFrame};
use motor_core::device::MotorDevice;
use motor_core::error::{MotorError, Result};
use motor_core::feedback::{FeedbackCache, FeedbackSnapshot};
use motor_core::model::{ModelCatalog, MotorModelSpec, PvTLimits, StaticModelCatalog};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

// RS01 and RS02 share one velocity and torque range, wider than the RS00's.
const RS02_V_MAX: f32 = 44.0;
const RS02_T_MAX: f32 = 17.0;
// RS02 firmware up to 0.2.2.11 maps position over ±12.5 rad instead of ±12.57 (source: MakerMods'
// maker-arm SDK). The protocol has no firmware version query, so the caller picks the model.
const RS02_OLD_P_MAX: f32 = 12.5;

// Parameter and unique-ID replies wait here for the blocking call that asked for them; replies nobody waits
// for are dropped beyond this many.
const RESPONSE_QUEUE_LEN: usize = 32;
const WAIT_POLL: Duration = Duration::from_micros(200);

const ROBSTRIDE_MIT_MODELS: &[MotorModelSpec] = &[
    MotorModelSpec {
        vendor: "robstride_mit",
        model: "rs-00",
        pmax: MIT_P_MAX,
        vmax: MIT_V_MAX,
        tmax: MIT_T_MAX,
    },
    MotorModelSpec {
        vendor: "robstride_mit",
        model: "rs-01",
        pmax: MIT_P_MAX,
        vmax: RS02_V_MAX,
        tmax: RS02_T_MAX,
    },
    MotorModelSpec {
        vendor: "robstride_mit",
        model: "rs-02",
        pmax: MIT_P_MAX,
        vmax: RS02_V_MAX,
        tmax: RS02_T_MAX,
    },
    MotorModelSpec {
        vendor: "robstride_mit",
        model: "rs-02-p12.5",
        pmax: RS02_OLD_P_MAX,
        vmax: RS02_V_MAX,
        tmax: RS02_T_MAX,
    },
    MotorModelSpec {
        vendor: "robstride_mit",
        model: "rs-03",
        pmax: MIT_P_MAX,
        vmax: MIT_V_MAX,
        tmax: MIT_T_MAX,
    },
    MotorModelSpec {
        vendor: "robstride_mit",
        model: "rs-04",
        pmax: MIT_P_MAX,
        vmax: MIT_V_MAX,
        tmax: MIT_T_MAX,
    },
    MotorModelSpec {
        vendor: "robstride_mit",
        model: "rs-05",
        pmax: MIT_P_MAX,
        vmax: MIT_V_MAX,
        tmax: MIT_T_MAX,
    },
    MotorModelSpec {
        vendor: "robstride_mit",
        model: "rs-06",
        pmax: MIT_P_MAX,
        vmax: MIT_V_MAX,
        tmax: MIT_T_MAX,
    },
];

const ROBSTRIDE_MIT_CATALOG: StaticModelCatalog = StaticModelCatalog {
    vendor_name: "robstride_mit",
    models: ROBSTRIDE_MIT_MODELS,
};

pub fn model_limits(model: &str) -> Option<(f32, f32, f32)> {
    ROBSTRIDE_MIT_CATALOG
        .get(model)
        .map(|spec| (spec.pmax, spec.vmax, spec.tmax))
}

#[derive(Debug, Clone, Copy)]
pub struct RobstrideMitStatus {
    pub feedback: Option<MitFeedback>,
    pub fault_code: Option<u32>,
}

/// One motor on the standard-frame MIT protocol.
///
/// Every motor of a bus answers on the same host ID, with its own ID in the first byte, so replies are routed
/// by that byte. Feedback and fault words land in two caches that count and time-stamp what they receive.
/// The `send_*` and `request_fault` methods only send; the other commands also wait for the reply to
/// the frame they sent, and a reply received before it never counts.
///
/// Legacy firmware (before RS00 0.0.3.27 and RS02 0.2.3.32) answers the fault query with five bytes, does not
/// answer parameter reads and leaves the mode bits of its feedback at zero: see `read_run_mode`.
pub struct RobstrideMitMotor {
    pub motor_id: u16,
    pub feedback_id: u16,
    pub model: String,
    bus: Arc<dyn CanBus>,
    limits: PvTLimits,
    response_queue: Mutex<VecDeque<CanFrame>>,
    feedback: FeedbackCache<MitFeedback>,
    fault: FeedbackCache<FaultWord>,
}

impl RobstrideMitMotor {
    pub fn new(motor_id: u16, feedback_id: u16, model: &str, bus: Arc<dyn CanBus>) -> Result<Self> {
        validate_node_id(motor_id)?;
        validate_host_id(feedback_id)?;
        let spec = ROBSTRIDE_MIT_CATALOG.get(model).ok_or_else(|| {
            MotorError::InvalidArgument(format!("unknown RobStride MIT model: {model}"))
        })?;
        Ok(Self {
            motor_id,
            feedback_id,
            model: model.to_string(),
            bus,
            limits: PvTLimits::from_spec(spec),
            response_queue: Mutex::new(VecDeque::new()),
            feedback: FeedbackCache::new(),
            fault: FeedbackCache::new(),
        })
    }

    /// The latest feedback, with its age and the number of feedback frames received so far.
    pub fn latest_state_snapshot(&self) -> Option<FeedbackSnapshot<MitFeedback>> {
        self.feedback.latest().ok().flatten()
    }

    /// The latest fault word, with its age and the number of fault words received so far.
    pub fn latest_fault_snapshot(&self) -> Option<FeedbackSnapshot<FaultWord>> {
        self.fault.latest().ok().flatten()
    }

    fn send_std_frame(&self, arbitration_id: u32, payload: [u8; 8]) -> Result<()> {
        self.bus.send(CanFrame {
            arbitration_id,
            data: payload,
            dlc: 8,
            is_extended: false,
            is_rx: false,
        })
    }

    fn send_to_motor(&self, payload: [u8; 8]) -> Result<()> {
        self.send_std_frame(u32::from(self.motor_id), payload)
    }

    fn timeout_error(&self) -> MotorError {
        MotorError::Timeout(format!(
            "robstride_mit response timeout id=0x{:X}",
            self.motor_id
        ))
    }

    fn clear_responses(&self) -> Result<()> {
        self.response_queue
            .lock()
            .map_err(|_| MotorError::Io("response queue lock poisoned".to_string()))?
            .clear();
        Ok(())
    }

    fn pop_matching_response<F>(&self, timeout: Duration, mut predicate: F) -> Result<CanFrame>
    where
        F: FnMut(&CanFrame) -> bool,
    {
        let deadline = Instant::now() + timeout;
        loop {
            let found = {
                let mut pending = self
                    .response_queue
                    .lock()
                    .map_err(|_| MotorError::Io("response queue lock poisoned".to_string()))?;
                pending
                    .iter()
                    .position(&mut predicate)
                    .and_then(|index| pending.remove(index))
            };
            if let Some(frame) = found {
                return Ok(frame);
            }
            if Instant::now() >= deadline {
                return Err(self.timeout_error());
            }
            std::thread::sleep(WAIT_POLL);
        }
    }

    /// Wait for a cache entry newer than `since`, the cache's count before the request was sent.
    fn wait_newer<T: Clone>(
        &self,
        cache: &FeedbackCache<T>,
        since: u64,
        timeout: Duration,
    ) -> Result<T> {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(snapshot) = cache.latest()? {
                if snapshot.sequence > since {
                    return Ok(snapshot.state);
                }
            }
            if Instant::now() >= deadline {
                return Err(self.timeout_error());
            }
            std::thread::sleep(WAIT_POLL);
        }
    }

    fn wait_feedback_after(&self, since: u64, timeout: Duration) -> Result<MitFeedback> {
        self.wait_newer(&self.feedback, since, timeout)
    }

    /// Send `payload` and wait for feedback received after it.
    fn command_for_feedback(&self, payload: [u8; 8], timeout: Duration) -> Result<MitFeedback> {
        let since = self.feedback.sequence()?;
        self.send_to_motor(payload)?;
        self.wait_feedback_after(since, timeout)
    }

    fn wait_unique_id_reply(&self, timeout: Duration) -> Result<[u8; 8]> {
        let frame = self.pop_matching_response(timeout, |frame| {
            frame.arbitration_id == u32::from(self.motor_id) && frame.dlc >= 8
        })?;
        Ok(frame.data)
    }

    fn wait_param_reply(&self, mode_type: u16, index: u16, timeout: Duration) -> Result<[u8; 4]> {
        let expected_id = typed_id(mode_type, self.motor_id);
        let frame = self.pop_matching_response(timeout, |frame| {
            frame.arbitration_id == expected_id
                && frame.dlc >= 8
                && u16::from_le_bytes([frame.data[0], frame.data[1]]) == index
        })?;
        let (_, value) = decode_param_reply(frame.data);
        Ok(value)
    }

    fn command_for_unique_id(&self, payload: [u8; 8], timeout: Duration) -> Result<[u8; 8]> {
        self.clear_responses()?;
        self.send_to_motor(payload)?;
        self.wait_unique_id_reply(timeout)
    }

    fn mit_payload(&self, pos: f32, vel: f32, kp: f32, kd: f32, tau: f32) -> Result<[u8; 8]> {
        // A NaN would pack as the bottom of its range.
        if ![pos, vel, kp, kd, tau]
            .iter()
            .all(|value| value.is_finite())
        {
            return Err(MotorError::InvalidArgument(format!(
                "MIT command must be finite, got pos={pos} vel={vel} kp={kp} kd={kd} tau={tau}"
            )));
        }
        let payload = encode_mit(pos, vel, kp, kd, tau, &self.limits);
        if mit_collides_with_command(&payload) {
            return Err(MotorError::InvalidArgument(format!(
                "MIT command packs to a management command, got pos={pos} vel={vel} kp={kp} kd={kd}: lower one of them"
            )));
        }
        Ok(payload)
    }

    /// Send an MIT command without waiting; the motor's reply updates the feedback cache. Position, velocity
    /// and torque are clamped to the model's ranges; a command that is not finite, or that would pack to a
    /// management command, is refused and nothing is sent.
    pub fn send_mit(&self, pos: f32, vel: f32, kp: f32, kd: f32, tau: f32) -> Result<()> {
        self.send_to_motor(self.mit_payload(pos, vel, kp, kd, tau)?)
    }

    /// Send an enable without waiting; the motor's reply updates the feedback cache.
    pub fn send_enable(&self) -> Result<()> {
        self.send_to_motor(encode_enable())
    }

    /// Send a stop without waiting; the motor's reply updates the feedback cache.
    pub fn send_disable(&self) -> Result<()> {
        self.send_to_motor(encode_stop())
    }

    /// Ask for the fault word without waiting, and without clearing faults; the reply updates the fault
    /// cache.
    pub fn request_fault(&self) -> Result<()> {
        self.send_to_motor(encode_clear_or_fault_query(0x00))
    }

    /// Clear faults without waiting. The motor answers with feedback, so this is also the only way to ask a
    /// motor for its state without commanding it.
    pub fn send_clear_fault(&self) -> Result<()> {
        self.send_to_motor(encode_clear_or_fault_query(0xFF))
    }

    pub fn enable_drive(&self, timeout: Duration) -> Result<MitFeedback> {
        self.command_for_feedback(encode_enable(), timeout)
    }

    pub fn disable_drive(&self, timeout: Duration) -> Result<MitFeedback> {
        self.command_for_feedback(encode_stop(), timeout)
    }

    pub fn set_current_position_zero(&self, timeout: Duration) -> Result<MitFeedback> {
        self.command_for_feedback(encode_zero(), timeout)
    }

    pub fn clear_fault(&self, timeout: Duration) -> Result<MitFeedback> {
        self.command_for_feedback(encode_clear_or_fault_query(0xFF), timeout)
    }

    pub fn query_fault(&self, timeout: Duration) -> Result<u32> {
        let since = self.fault.sequence()?;
        self.request_fault()?;
        self.wait_newer(&self.fault, since, timeout)
            .map(|fault| fault.word)
    }

    pub fn query_status(&self, timeout: Duration) -> Result<RobstrideMitStatus> {
        let fault_code = self.query_fault(timeout).ok();
        let feedback = self.feedback.latest()?.map(|snapshot| snapshot.state);
        Ok(RobstrideMitStatus {
            feedback,
            fault_code,
        })
    }

    pub fn set_mode(&self, mode: u8, timeout: Duration) -> Result<MitFeedback> {
        if !matches!(mode, MODE_MIT | MODE_POSITION | MODE_VELOCITY) {
            return Err(MotorError::InvalidArgument(format!(
                "invalid RobStride MIT mode {mode}, expected 0(MIT), 1(position), or 2(velocity)"
            )));
        }
        self.command_for_feedback(encode_set_mode(mode), timeout)
    }

    pub fn set_can_id(&self, new_id: u8, timeout: Duration) -> Result<[u8; 8]> {
        validate_node_id(u16::from(new_id))?;
        self.command_for_unique_id(encode_set_can_id(new_id), timeout)
    }

    pub fn set_protocol(&self, protocol: u8, timeout: Duration) -> Result<[u8; 8]> {
        if !matches!(protocol, PROTOCOL_PRIVATE | PROTOCOL_CANOPEN | PROTOCOL_MIT) {
            return Err(MotorError::InvalidArgument(format!(
                "invalid RobStride protocol command {protocol}, expected 0(private), 1(canopen), or 2(mit)"
            )));
        }
        self.command_for_unique_id(encode_set_protocol(protocol), timeout)
    }

    pub fn set_host_id(&self, host_id: u8, timeout: Duration) -> Result<[u8; 8]> {
        validate_host_id(u16::from(host_id))?;
        self.command_for_unique_id(encode_set_host_id(host_id), timeout)
    }

    pub fn save(&self, timeout: Duration) -> Result<[u8; 8]> {
        self.command_for_unique_id(encode_save(), timeout)
    }

    pub fn set_active_report(&self, enable: bool, timeout: Duration) -> Result<MitFeedback> {
        self.command_for_feedback(encode_active_report(enable), timeout)
    }

    /// Send an MIT command and wait for the motor's feedback. Position, velocity and torque are clamped to
    /// the model's ranges.
    pub fn command_mit(
        &self,
        pos: f32,
        vel: f32,
        kp: f32,
        kd: f32,
        tau: f32,
        timeout: Duration,
    ) -> Result<MitFeedback> {
        self.command_for_feedback(self.mit_payload(pos, vel, kp, kd, tau)?, timeout)
    }

    pub fn command_position(
        &self,
        pos_rad: f32,
        velocity_rad_s: f32,
        timeout: Duration,
    ) -> Result<MitFeedback> {
        self.set_mode(MODE_POSITION, timeout)?;
        self.enable_drive(timeout)?;
        let since = self.feedback.sequence()?;
        self.send_std_frame(
            position_cmd_id(self.motor_id),
            encode_position_control(pos_rad, velocity_rad_s.abs()),
        )?;
        self.wait_feedback_after(since, timeout)
    }

    pub fn command_velocity(
        &self,
        velocity_rad_s: f32,
        current_limit_a: f32,
        timeout: Duration,
    ) -> Result<MitFeedback> {
        self.set_mode(MODE_VELOCITY, timeout)?;
        self.enable_drive(timeout)?;
        let since = self.feedback.sequence()?;
        self.send_std_frame(
            velocity_cmd_id(self.motor_id),
            encode_velocity_control(velocity_rad_s, current_limit_a.abs()),
        )?;
        self.wait_feedback_after(since, timeout)
    }

    pub fn read_parameter(&self, index: u16, timeout: Duration) -> Result<[u8; 4]> {
        self.clear_responses()?;
        self.send_std_frame(param_read_id(self.motor_id), encode_param_read(index))?;
        self.wait_param_reply(PARAM_READ_TYPE, index, timeout)
    }

    /// Read the run mode, or `None` if the motor does not answer within `timeout`.
    ///
    /// Legacy firmware has no parameter access, so no answer is how it is told apart: such a motor reports
    /// neither its run mode nor, in the mode bits of its feedback, whether its drive is enabled.
    pub fn read_run_mode(&self, timeout: Duration) -> Result<Option<u8>> {
        match self.read_parameter(PARAM_RUN_MODE, timeout) {
            Ok(raw) => Ok(Some(raw[0])),
            Err(MotorError::Timeout(_)) => Ok(None),
            Err(error) => Err(error),
        }
    }

    pub fn write_parameter(
        &self,
        index: u16,
        raw_value: [u8; 4],
        timeout: Duration,
    ) -> Result<[u8; 4]> {
        self.clear_responses()?;
        self.send_std_frame(
            param_write_id(self.motor_id),
            encode_param_write(index, raw_value),
        )?;
        self.wait_param_reply(PARAM_WRITE_TYPE, index, timeout)
    }

    fn is_host_reply(&self, frame: &CanFrame) -> bool {
        frame.arbitration_id == u32::from(self.feedback_id)
            && frame.dlc >= 1
            && u16::from(frame.data[0]) == self.motor_id
    }
}

impl MotorDevice for RobstrideMitMotor {
    fn vendor(&self) -> &'static str {
        "robstride_mit"
    }

    fn model(&self) -> &str {
        &self.model
    }

    fn motor_id(&self) -> u16 {
        self.motor_id
    }

    fn feedback_id(&self) -> u16 {
        self.feedback_id
    }

    fn enable(&self) -> Result<()> {
        self.enable_drive(Duration::from_millis(250)).map(|_| ())
    }

    fn disable(&self) -> Result<()> {
        self.disable_drive(Duration::from_millis(250)).map(|_| ())
    }

    fn accepts_frame(&self, frame: &CanFrame) -> bool {
        !frame.is_extended
            && (self.is_host_reply(frame)
                || frame.arbitration_id == u32::from(self.motor_id)
                || frame.arbitration_id == param_read_id(self.motor_id)
                || frame.arbitration_id == param_write_id(self.motor_id))
    }

    fn process_feedback_frame(&self, frame: CanFrame) -> Result<()> {
        if self.is_host_reply(&frame) {
            return match classify_host_reply(frame.data, frame.dlc) {
                Some(HostReply::Feedback) => self
                    .feedback
                    .update(decode_feedback_with_limits(frame.data, &self.limits)),
                Some(HostReply::Fault(fault)) => self.fault.update(fault),
                None => Ok(()),
            };
        }
        let mut pending = self
            .response_queue
            .lock()
            .map_err(|_| MotorError::Io("response queue lock poisoned".to_string()))?;
        if pending.len() == RESPONSE_QUEUE_LEN {
            pending.pop_front();
        }
        pending.push_back(frame);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use motor_core::test_support::MockBus;
    use std::thread;

    const HOST_ID: u16 = 0xFD;
    const TIMEOUT: Duration = Duration::from_millis(200);

    fn host_frame(data: [u8; 8], dlc: u8) -> CanFrame {
        CanFrame {
            arbitration_id: u32::from(HOST_ID),
            data,
            dlc,
            is_extended: false,
            is_rx: true,
        }
    }

    fn feedback_frame(motor_id: u8) -> CanFrame {
        host_frame([motor_id, 0x80, 0x00, 0x80, 0x08, 0x00, 0x80, 0xFA], 8)
    }

    fn motor(motor_id: u16, model: &str) -> (Arc<MockBus>, Arc<RobstrideMitMotor>) {
        let bus = Arc::new(MockBus::new());
        let motor = RobstrideMitMotor::new(motor_id, HOST_ID, model, bus.clone()).expect("motor");
        (bus, Arc::new(motor))
    }

    /// Answer each of the next `replies.len()` frames the motor sends with the matching reply, as a motor
    /// would: after the request.
    fn answer(
        bus: &Arc<MockBus>,
        motor: &Arc<RobstrideMitMotor>,
        replies: Vec<CanFrame>,
    ) -> thread::JoinHandle<()> {
        let (bus, motor) = (Arc::clone(bus), Arc::clone(motor));
        thread::spawn(move || {
            for (index, reply) in replies.into_iter().enumerate() {
                while bus.sent.lock().expect("sent").len() <= index {
                    thread::sleep(Duration::from_micros(100));
                }
                motor.process_feedback_frame(reply).expect("reply");
            }
        })
    }

    #[test]
    fn mit_command_uses_standard_motor_id_and_packed_payload() {
        let (bus, motor) = motor(7, "rs-00");
        let replies = answer(&bus, &motor, vec![feedback_frame(7)]);
        motor
            .command_mit(0.0, 0.0, 250.0, 2.5, 0.0, TIMEOUT)
            .expect("mit command");
        replies.join().expect("replies");
        let sent = bus.sent.lock().expect("sent");
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0].arbitration_id, 7);
        assert!(!sent[0].is_extended);
        assert_eq!(
            sent[0].data,
            [0x80, 0x00, 0x80, 0x08, 0x00, 0x80, 0x08, 0x00]
        );
    }

    #[test]
    fn velocity_command_uses_typed_standard_id() {
        let (bus, motor) = motor(7, "rs-00");
        let replies = answer(&bus, &motor, vec![feedback_frame(7); 3]);
        motor
            .command_velocity(5.0, 2.0, TIMEOUT)
            .expect("velocity command");
        replies.join().expect("replies");
        let sent = bus.sent.lock().expect("sent");
        assert_eq!(sent[0].arbitration_id, 7);
        assert_eq!(sent[0].data, encode_set_mode(MODE_VELOCITY));
        assert_eq!(sent[1].arbitration_id, 7);
        assert_eq!(sent[1].data, encode_enable());
        assert_eq!(sent[2].arbitration_id, velocity_cmd_id(7));
        assert_eq!(
            f32::from_le_bytes(sent[2].data[0..4].try_into().unwrap()),
            5.0
        );
        assert_eq!(
            f32::from_le_bytes(sent[2].data[4..8].try_into().unwrap()),
            2.0
        );
    }

    #[test]
    fn feedback_received_before_a_command_does_not_answer_it() {
        let (_bus, motor) = motor(7, "rs-00");
        motor
            .process_feedback_frame(feedback_frame(7))
            .expect("stale feedback");
        let result = motor.enable_drive(Duration::from_millis(5));
        assert!(matches!(result, Err(MotorError::Timeout(_))));
    }

    #[test]
    fn rs02_packs_and_unpacks_over_its_own_ranges() {
        assert_eq!(model_limits("rs-00"), Some((12.57, 33.0, 14.0)));
        assert_eq!(model_limits("rs-02"), Some((12.57, 44.0, 17.0)));
        let (bus, motor) = motor(2, "rs-02");
        motor.send_mit(0.0, 0.0, 0.0, 0.0, 17.0).expect("send");
        let sent = bus.sent.lock().expect("sent")[0];
        assert_eq!(
            sent.data,
            encode_mit(0.0, 0.0, 0.0, 0.0, 17.0, &motor.limits)
        );
        // Full scale on an RS02, which an RS00 would send for 14 Nm.
        assert_eq!(sent.data[6] & 0x0F, 0x0F);
        assert_eq!(sent.data[7], 0xFF);

        motor
            .process_feedback_frame(host_frame([2, 0x80, 0x00, 0x80, 0x0F, 0xFF, 0x80, 0xFA], 8))
            .expect("feedback");
        let state = motor.latest_state_snapshot().expect("state").state;
        assert!((state.torque_nm - 17.0).abs() < 1e-3);
    }

    #[test]
    fn non_finite_mit_commands_are_rejected_and_not_sent() {
        let (bus, motor) = motor(1, "rs-00");
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert!(motor.send_mit(bad, 0.0, 1.0, 0.1, 0.0).is_err());
            assert!(motor.send_mit(0.0, 0.0, 1.0, 0.1, bad).is_err());
        }
        assert!(bus.sent.lock().expect("sent").is_empty());
    }

    #[test]
    fn motors_sharing_a_host_id_only_take_their_own_replies() {
        let (_bus, first) = motor(1, "rs-00");
        let (_bus, second) = motor(2, "rs-02");
        let frame = feedback_frame(2);
        assert!(!first.accepts_frame(&frame));
        assert!(second.accepts_frame(&frame));
        // An empty frame on the host ID belongs to nobody.
        assert!(!second.accepts_frame(&host_frame([0; 8], 0)));
    }

    #[test]
    fn feedback_and_fault_words_count_separately() {
        let (_bus, motor) = motor(7, "rs-00");
        assert!(motor.latest_state_snapshot().is_none());
        assert!(motor.latest_fault_snapshot().is_none());

        motor
            .process_feedback_frame(feedback_frame(7))
            .expect("feedback");
        motor
            .process_feedback_frame(host_frame([7, 0, 0, 0, 0, 0, 0, 0], 8))
            .expect("fault word");
        let state = motor.latest_state_snapshot().expect("state");
        assert_eq!(state.sequence, 1);
        assert_eq!(state.state.mode_state, MODE_STATE_RUN);
        let fault = motor.latest_fault_snapshot().expect("fault");
        assert_eq!((fault.sequence, fault.state.word), (1, 0));
        assert!(!fault.state.legacy_format);
    }

    #[test]
    fn legacy_firmware_fault_word_is_five_bytes() {
        let (bus, motor) = motor(7, "rs-00");
        let replies = answer(
            &bus,
            &motor,
            vec![host_frame([7, 0x04, 0x00, 0x00, 0x00, 0, 0, 0], 5)],
        );
        assert_eq!(motor.query_fault(TIMEOUT).expect("fault"), 4);
        replies.join().expect("replies");
        let sent = bus.sent.lock().expect("sent");
        assert_eq!(sent[0].data, encode_clear_or_fault_query(0x00));
        // The fault word is not feedback.
        assert!(motor.latest_state_snapshot().is_none());
        assert!(
            motor
                .latest_fault_snapshot()
                .expect("fault")
                .state
                .legacy_format
        );
    }

    #[test]
    fn an_mit_command_that_packs_to_a_management_command_is_not_sent() {
        for model in ["rs-00", "rs-02", "rs-02-p12.5"] {
            let (bus, motor) = motor(2, model);
            let (pmax, vmax, tmax) = model_limits(model).expect("model");
            // The last two bytes pick the command: the top of the torque range spells 0xFF 0xFF, and
            // kd = 5 with a torque 3 counts below the top spells 0xFF 0xFC, an enable.
            for (kd, tau) in [
                (5.0, tmax),
                (5.0, 0.0),
                (4.99, -tmax),
                (5.0, tmax * 4089.0 / 4095.0 * 2.0 - tmax),
            ] {
                let refused = motor.send_mit(pmax, vmax, 500.0, kd, tau);
                assert!(
                    matches!(refused, Err(MotorError::InvalidArgument(_))),
                    "{model} kd={kd} tau={tau}"
                );
                let waited = motor.command_mit(pmax + 1.0, vmax + 1.0, 600.0, kd, tau, TIMEOUT);
                assert!(matches!(waited, Err(MotorError::InvalidArgument(_))));
            }
            assert!(bus.sent.lock().expect("sent").is_empty());

            // One step off the top of any of the four fields is an ordinary command.
            motor.send_mit(pmax, vmax, 500.0, 4.9, tmax).expect("kd");
            motor.send_mit(pmax, vmax, 499.0, 5.0, tmax).expect("kp");
            motor
                .send_mit(pmax, vmax * 0.99, 500.0, 5.0, tmax)
                .expect("vel");
            motor
                .send_mit(pmax * 0.99, vmax, 500.0, 5.0, tmax)
                .expect("pos");
            let sent = bus.sent.lock().expect("sent");
            assert_eq!(sent.len(), 4);
            assert!(sent.iter().all(|frame| frame.data[..6] != [0xFF; 6]));
        }
    }

    #[test]
    fn rs02_position_scales_with_the_firmware_model() {
        // Old RS02 firmware maps position over ±12.5 rad, current firmware over ±12.57.
        for (model, pmax) in [("rs-02", 12.57_f32), ("rs-02-p12.5", 12.5_f32)] {
            let (bus, motor) = motor(2, model);
            assert_eq!(model_limits(model), Some((pmax, 44.0, 17.0)));
            motor.send_mit(pmax, 0.0, 0.0, 0.0, 0.0).expect("top");
            motor.send_mit(-pmax, 0.0, 0.0, 0.0, 0.0).expect("bottom");
            motor
                .send_mit(pmax / 2.0, 0.0, 0.0, 0.0, 0.0)
                .expect("half");
            {
                let sent = bus.sent.lock().expect("sent");
                assert_eq!(sent[0].data[..2], [0xFF, 0xFF]);
                assert_eq!(sent[1].data[..2], [0x00, 0x00]);
                assert_eq!(sent[2].data[..2], [0xBF, 0xFF]);
            }
            for (raw, expected) in [([0xFF, 0xFF], pmax), ([0x00, 0x00], -pmax)] {
                motor
                    .process_feedback_frame(host_frame(
                        [2, raw[0], raw[1], 0x80, 0x08, 0x00, 0x80, 0xFA],
                        8,
                    ))
                    .expect("feedback");
                let position = motor
                    .latest_state_snapshot()
                    .expect("state")
                    .state
                    .position_rad;
                assert!((position - expected).abs() < 1e-5, "{model}: {position}");
            }
        }
        // The same raw position is 0.56 % further out on current firmware.
        let (_bus, old) = motor(2, "rs-02-p12.5");
        let (_bus, current) = motor(2, "rs-02");
        let frame = host_frame([2, 0xC0, 0x00, 0x80, 0x08, 0x00, 0x80, 0xFA], 8);
        old.process_feedback_frame(frame).expect("old");
        current.process_feedback_frame(frame).expect("current");
        let old = old.latest_state_snapshot().expect("old").state.position_rad;
        let current = current
            .latest_state_snapshot()
            .expect("current")
            .state
            .position_rad;
        assert!((current / old - 12.57 / 12.5).abs() < 1e-4);
    }

    #[test]
    fn run_mode_is_none_when_legacy_firmware_does_not_answer() {
        let (bus, motor) = motor(3, "rs-02");
        assert_eq!(
            motor.read_run_mode(Duration::from_millis(5)).expect("read"),
            None
        );
        {
            let sent = bus.sent.lock().expect("sent");
            assert_eq!(sent[0].arbitration_id, param_read_id(3));
            assert_eq!(sent[0].data, encode_param_read(PARAM_RUN_MODE));
        }

        let reply = CanFrame {
            arbitration_id: param_read_id(3),
            data: [0x05, 0x70, 0, 0, MODE_POSITION, 0, 0, 0],
            dlc: 8,
            is_extended: false,
            is_rx: true,
        };
        let replies = answer(&bus, &motor, vec![reply, reply]);
        assert_eq!(
            motor.read_run_mode(TIMEOUT).expect("read"),
            Some(MODE_POSITION)
        );
        replies.join().expect("replies");
    }

    #[test]
    fn unanswered_replies_do_not_pile_up() {
        let (_bus, motor) = motor(3, "rs-00");
        let reply = CanFrame {
            arbitration_id: param_read_id(3),
            data: [0; 8],
            dlc: 8,
            is_extended: false,
            is_rx: true,
        };
        for _ in 0..(RESPONSE_QUEUE_LEN * 2) {
            motor.process_feedback_frame(reply).expect("reply");
        }
        assert_eq!(
            motor.response_queue.lock().expect("queue").len(),
            RESPONSE_QUEUE_LEN
        );
    }
}
