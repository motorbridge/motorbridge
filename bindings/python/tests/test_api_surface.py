from __future__ import annotations

import json
from pathlib import Path


def test_api_surface_includes_binding_parity_metadata() -> None:
    root = Path(__file__).resolve().parents[3]
    surface = json.loads((root / "bindings" / "api_surface.json").read_text(encoding="utf-8"))

    assert surface["schema"] == 1
    assert "motor_abi_version" in surface["abi"]["metadata"]
    assert "motor_abi_capabilities_json" in surface["abi"]["metadata"]
    assert "motorbridge.abi_version()" in surface["bindings"]["python"]["module_metadata"]
    assert "motorbridge::abi_version()" in surface["bindings"]["cpp"]["namespace_metadata"]
    assert "Motor.robstride_ping_host_id(host_id, timeout_ms)" in surface["bindings"]["motor_methods"]
    assert "Motor.robstride_get_fault_report()" in surface["bindings"]["motor_methods"]
    assert "motor_handle_get_state_snapshot" in surface["abi"]["state_and_feedback"]
    assert "Motor.get_state_snapshot()" in surface["bindings"]["motor_methods"]
    assert "motor_controller_add_robstride_mit_motor" in surface["abi"]["controller"]
    assert "motor_handle_robstride_mit_get_fault" in surface["abi"]["robstride_mit"]
    assert (
        "Controller.add_robstride_mit_motor(motor_id, feedback_id, model)"
        in surface["bindings"]["controller_methods"]
    )
    assert "Motor.robstride_mit_get_run_mode(timeout_ms)" in surface["bindings"]["motor_methods"]
    assert "robstride_mit" in surface["vendors"]
