import ctypes
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from motorbridge import RobstrideMitFault
from motorbridge.abi import Abi, CState, CStateMetadata
from motorbridge.core import Controller, Motor
from motorbridge.errors import CallError


def make_motor(lib):
    motor = Motor.__new__(Motor)
    motor._ptr = 1
    motor._abi = SimpleNamespace(lib=lib)
    return motor


def make_controller(lib):
    controller = Controller.__new__(Controller)
    controller._ptr = 1
    controller._abi = SimpleNamespace(lib=lib)
    return controller


def test_add_robstride_mit_motor_passes_ids_and_model():
    add = Mock(return_value=7)
    controller = make_controller(SimpleNamespace(motor_controller_add_robstride_mit_motor=add))
    motor = controller.add_robstride_mit_motor(2, 0xFD, "rs-02")
    assert motor._ptr == 7
    add.assert_called_once_with(1, 2, 0xFD, b"rs-02")


@pytest.mark.parametrize(("motor_id", "host_id"), [(0, 0xFD), (128, 0xFD), (1, 0), (1, 256)])
def test_add_robstride_mit_motor_rejects_ids_out_of_range(motor_id, host_id):
    add = Mock()
    controller = make_controller(SimpleNamespace(motor_controller_add_robstride_mit_motor=add))
    with pytest.raises(ValueError, match="RobStride MIT"):
        controller.add_robstride_mit_motor(motor_id, host_id, "rs-00")
    add.assert_not_called()


def test_add_robstride_mit_motor_raises_on_native_error(monkeypatch):
    monkeypatch.setattr("motorbridge.core._err_text", lambda: "unknown RobStride MIT model: rs-99")
    controller = make_controller(
        SimpleNamespace(motor_controller_add_robstride_mit_motor=Mock(return_value=None))
    )
    with pytest.raises(CallError, match="rs-99"):
        controller.add_robstride_mit_motor(1, 0xFD, "rs-99")


def test_get_fault_is_none_before_the_first_fault_word():
    motor = make_motor(SimpleNamespace(motor_handle_robstride_mit_get_fault=lambda *_: 0))
    assert motor.robstride_mit_get_fault() is None


def test_get_fault_converts_age_and_keeps_the_full_word_and_counter():
    def read_fault(_handle, has, word, age_ns, sequence, legacy_format):
        ctypes.cast(has, ctypes.POINTER(ctypes.c_uint8))[0] = 1
        ctypes.cast(word, ctypes.POINTER(ctypes.c_uint32))[0] = 0x8000_0001
        ctypes.cast(age_ns, ctypes.POINTER(ctypes.c_uint64))[0] = 250_000_000
        ctypes.cast(sequence, ctypes.POINTER(ctypes.c_uint64))[0] = (1 << 40) + 3
        ctypes.cast(legacy_format, ctypes.POINTER(ctypes.c_uint8))[0] = 1
        return 0

    motor = make_motor(SimpleNamespace(motor_handle_robstride_mit_get_fault=read_fault))
    assert motor.robstride_mit_get_fault() == RobstrideMitFault(
        fault_word=0x8000_0001, age_s=0.25, sequence=(1 << 40) + 3, legacy_format=True
    )


def test_request_fault_raises_on_native_error(monkeypatch):
    monkeypatch.setattr("motorbridge.core._err_text", lambda: "requires a RobStride MIT motor")
    motor = make_motor(SimpleNamespace(motor_handle_robstride_mit_request_fault=lambda _handle: -1))
    with pytest.raises(CallError, match="requires a RobStride MIT motor"):
        motor.robstride_mit_request_fault()


def test_run_mode_is_none_when_legacy_firmware_does_not_answer():
    read = Mock(return_value=0)
    motor = make_motor(SimpleNamespace(motor_handle_robstride_mit_get_run_mode=read))
    assert motor.robstride_mit_get_run_mode(timeout_ms=50) is None
    assert read.call_args.args[:2] == (1, 50)


def test_run_mode_returns_the_mode_the_motor_reports():
    def read_run_mode(_handle, _timeout_ms, has, run_mode):
        ctypes.cast(has, ctypes.POINTER(ctypes.c_uint8))[0] = 1
        ctypes.cast(run_mode, ctypes.POINTER(ctypes.c_uint8))[0] = 2
        return 0

    motor = make_motor(SimpleNamespace(motor_handle_robstride_mit_get_run_mode=read_run_mode))
    assert motor.robstride_mit_get_run_mode() == 2


def test_state_snapshot_reports_the_fault_flag():
    def read_snapshot(_handle, state, metadata):
        native = ctypes.cast(state, ctypes.POINTER(CState))[0]
        native.has_value = 1
        native.status_code = 2
        native.fault_code = 1
        ctypes.cast(metadata, ctypes.POINTER(CStateMetadata))[0].feedback_sequence = 5
        return 0

    motor = make_motor(SimpleNamespace(motor_handle_get_state_snapshot=read_snapshot))
    snapshot = motor.get_state_snapshot()
    assert snapshot is not None
    assert snapshot.state.status_code == 2
    assert snapshot.state.fault_code == 1


def test_robstride_mit_bindings_declare_their_native_types():
    abi = Abi.__new__(Abi)
    abi.lib = Mock()
    abi._bind()
    add = abi.lib.motor_controller_add_robstride_mit_motor
    assert add.argtypes == [ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint16, ctypes.c_char_p]
    assert add.restype is ctypes.c_void_p
    fault = abi.lib.motor_handle_robstride_mit_get_fault
    assert fault.argtypes == [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_uint64),
        ctypes.POINTER(ctypes.c_uint64),
        ctypes.POINTER(ctypes.c_uint8),
    ]
    run_mode = abi.lib.motor_handle_robstride_mit_get_run_mode
    assert run_mode.argtypes == [
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.POINTER(ctypes.c_uint8),
    ]
    assert abi.lib.motor_handle_robstride_mit_request_fault.argtypes == [ctypes.c_void_p]
