use crate::motor::RobstrideMitMotor;
use crate::objects::{
    classify_host_reply, encode_clear_or_fault_query, validate_host_id, validate_node_id, HostReply,
};
use motor_core::bus::{open_can_bus, CanBus, CanFrame};
use motor_core::controller::CoreController;
use motor_core::error::{MotorError, Result};
use motor_core::vendor_controller::VendorController;
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy)]
pub struct RobstrideMitScanHit {
    pub node_id: u16,
    pub host_id: u16,
    pub fault_code: Option<u32>,
}

pub struct RobstrideMitController {
    controller: VendorController<RobstrideMitMotor>,
}

impl RobstrideMitController {
    pub fn new(bus: Arc<dyn CanBus>) -> Self {
        Self {
            controller: VendorController::new(bus),
        }
    }

    /// Wrap an existing shared `CoreController` (mixed-vendor bus): this
    /// controller's motors join the shared core's device table, sharing one
    /// bus fd and one background receive thread with other vendors.
    pub fn new_shared(core: Arc<CoreController>) -> Self {
        Self {
            controller: VendorController::new_shared(core),
        }
    }

    pub fn new_socketcan(channel: &str) -> Result<Self> {
        Ok(Self::new(open_can_bus(channel)?))
    }

    pub fn add_motor(
        &self,
        motor_id: u16,
        feedback_id: u16,
        model: &str,
    ) -> Result<Arc<RobstrideMitMotor>> {
        self.controller.add_motor_with(motor_id, |bus| {
            RobstrideMitMotor::new(motor_id, feedback_id, model, bus)
        })
    }

    pub fn get_motor(&self, motor_id: u16) -> Result<Arc<RobstrideMitMotor>> {
        self.controller.get_motor(motor_id)
    }

    pub fn poll_feedback_once(&self) -> Result<()> {
        self.controller.poll_feedback_once()
    }

    pub fn enable_all(&self) -> Result<()> {
        self.controller.enable_all()
    }

    pub fn disable_all(&self) -> Result<()> {
        self.controller.disable_all()
    }

    pub fn shutdown(&self) -> Result<()> {
        self.controller.shutdown()
    }

    pub fn close_bus(&self) -> Result<()> {
        self.controller.close_bus()
    }

    fn bus(&self) -> Arc<dyn CanBus> {
        self.controller.bus()
    }

    fn send_std_frame(&self, arbitration_id: u32, payload: [u8; 8]) -> Result<()> {
        self.bus().send(CanFrame {
            arbitration_id,
            data: payload,
            dlc: 8,
            is_extended: false,
            is_rx: false,
        })
    }

    pub fn scan_ids(
        &self,
        start_id: u16,
        end_id: u16,
        host_id: u16,
        timeout: Duration,
    ) -> Result<Vec<RobstrideMitScanHit>> {
        validate_host_id(host_id)?;
        if start_id == 0 || end_id == 0 || start_id > 127 || end_id > 127 || start_id > end_id {
            return Err(MotorError::InvalidArgument(
                "invalid scan range, expected 1..127 and start<=end".to_string(),
            ));
        }
        let mut hits = Vec::new();
        for node in start_id..=end_id {
            validate_node_id(node)?;
            self.send_std_frame(u32::from(node), encode_clear_or_fault_query(0x00))?;
            let deadline = Instant::now() + timeout;
            let mut found = None;
            while Instant::now() < deadline {
                if let Some(frame) = self.bus().recv(Duration::from_millis(2))? {
                    if frame.is_extended
                        || frame.arbitration_id != u32::from(host_id)
                        || frame.dlc < 1
                        || u16::from(frame.data[0]) != node
                    {
                        continue;
                    }
                    // Legacy firmware answers with five bytes.
                    if let Some(HostReply::Fault(word)) = classify_host_reply(frame.data, frame.dlc)
                    {
                        found = Some(word.word);
                        break;
                    }
                }
            }
            if found.is_some() {
                hits.push(RobstrideMitScanHit {
                    node_id: node,
                    host_id,
                    fault_code: found,
                });
            }
        }
        Ok(hits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use motor_core::test_support::MockBus;

    const HOST_ID: u16 = 0xFD;

    fn host_frame(data: [u8; 8], dlc: u8) -> CanFrame {
        CanFrame {
            arbitration_id: u32::from(HOST_ID),
            data,
            dlc,
            is_extended: false,
            is_rx: true,
        }
    }

    fn wait_until(mut done: impl FnMut() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(2);
        while !done() {
            assert!(Instant::now() < deadline, "timed out");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn replies_on_a_shared_host_id_reach_the_motor_that_sent_them() {
        let bus = Arc::new(MockBus::new());
        let controller = RobstrideMitController::new(bus.clone());
        let motors: Vec<_> = (1..=7)
            .map(|id| {
                let model = if id == 2 || id == 3 { "rs-02" } else { "rs-00" };
                controller.add_motor(id, HOST_ID, model).expect("motor")
            })
            .collect();

        // Feedback from motors 7 down to 1, then a legacy five-byte fault word from motor 4.
        for id in (1..=7u8).rev() {
            bus.push_rx(host_frame(
                [id, 0x80, 0x00, 0x80, 0x08, 0x00, 0x80, 0xFA],
                8,
            ));
        }
        bus.push_rx(host_frame([4, 0x01, 0, 0, 0, 0, 0, 0], 5));

        wait_until(|| {
            motors
                .iter()
                .all(|motor| motor.latest_state_snapshot().is_some())
                && motors[3].latest_fault_snapshot().is_some()
        });
        for (motor, id) in motors.iter().zip(1u8..) {
            let snapshot = motor.latest_state_snapshot().expect("state");
            assert_eq!(snapshot.sequence, 1);
            assert_eq!(snapshot.state.motor_id, id);
            assert_eq!(
                motor.latest_fault_snapshot().map(|fault| fault.state.word),
                (id == 4).then_some(1)
            );
        }
        controller.close_bus().expect("close");
    }

    #[test]
    fn scan_finds_legacy_firmware_by_its_five_byte_fault_word() {
        let bus = Arc::new(MockBus::new());
        let controller = RobstrideMitController::new(bus.clone());
        bus.push_rx(host_frame([3, 0, 0, 0, 0, 0, 0, 0], 5));
        let hits = controller
            .scan_ids(3, 3, HOST_ID, Duration::from_millis(20))
            .expect("scan");
        assert_eq!(hits.len(), 1);
        assert_eq!((hits[0].node_id, hits[0].fault_code), (3, Some(0)));
    }
}
