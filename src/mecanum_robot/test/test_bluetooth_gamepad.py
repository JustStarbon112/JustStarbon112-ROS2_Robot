"""Tests for the Bluetooth gamepad pairing helpers."""

from mecanum_robot.bluetooth_gamepad import (
    GAMEPAD_BLUETOOTH_NAME,
    list_devices_script,
    local_list_command,
    local_pair_command,
    local_pair_mac_command,
    looks_like_gamepad,
    pair_mac_script,
    pairing_script,
    parse_device_lines,
    remote_list_command,
    remote_pair_command,
    remote_pair_mac_command,
)


def test_pairing_script_targets_named_device_and_reports_mac():
    script = pairing_script()
    # Grep for the advertised DS4 name and emit a machine-readable success line.
    assert GAMEPAD_BLUETOOTH_NAME in script
    assert "CONNECTED:" in script
    assert "NO_DEVICE" in script


def test_local_pair_command_runs_under_bash():
    command = local_pair_command()
    assert command[0] == "bash"
    assert command[1] == "-lc"
    assert GAMEPAD_BLUETOOTH_NAME in command[2]


def test_remote_pair_command_wraps_script_for_ssh():
    command = remote_pair_command("user@host")
    assert command[0] == "ssh"
    assert "user@host" in command
    # The remote command must carry the pairing sequence as a single argument.
    assert any("bluetoothctl" in part for part in command)


def test_looks_like_gamepad_matches_ds4_names():
    assert looks_like_gamepad("Wireless Controller")
    assert looks_like_gamepad("DUALSHOCK 4 Wireless Controller")
    assert looks_like_gamepad("Sony Computer Entertainment Wireless Controller")
    assert not looks_like_gamepad("Galaxy Buds")
    assert not looks_like_gamepad("")


def test_list_devices_script_scans_and_formats_each_device():
    script = list_devices_script(scan_seconds=5)
    assert "bluetoothctl --timeout 5 scan on" in script
    assert "bluetoothctl devices" in script
    # awk emits one ``MAC<TAB>Name`` record per known device.
    assert "\\t" in script


def test_parse_device_lines_handles_tabs_and_raw_bluetoothctl_output():
    output = "\n".join([
        "AC:FD:93:11:22:33\tDUALSHOCK 4 Wireless Controller",
        "Device 00:11:22:33:44:55 Galaxy Buds",
        "66:77:88:99:AA:BB\tWireless Controller",
        "not a device line",
        "",
    ])
    devices = parse_device_lines(output)
    assert ("66:77:88:99:AA:BB", "Wireless Controller") in devices
    assert ("00:11:22:33:44:55", "Galaxy Buds") in devices
    # Controllers are listed first so the GUI combo defaults to the gamepad.
    assert devices[0][1] in (
        "DUALSHOCK 4 Wireless Controller",
        "Wireless Controller",
    )
    assert all(name != "not a device line" for _mac, name in devices)


def test_parse_device_lines_deduplicates_by_mac():
    output = "AA:BB:CC:DD:EE:FF\tWireless Controller\nAA:BB:CC:DD:EE:FF\tWireless Controller\n"
    assert len(parse_device_lines(output)) == 1


def test_pair_mac_script_targets_explicit_mac_and_verifies():
    script = pair_mac_script("AA:BB:CC:DD:EE:FF")
    assert "bluetoothctl pair AA:BB:CC:DD:EE:FF" in script
    assert "bluetoothctl trust AA:BB:CC:DD:EE:FF" in script
    assert "bluetoothctl connect AA:BB:CC:DD:EE:FF" in script
    assert "CONNECTED:AA:BB:CC:DD:EE:FF" in script
    assert "FAILED:AA:BB:CC:DD:EE:FF" in script


def test_list_and_pair_mac_commands_for_both_hosts():
    local_list = local_list_command()
    assert local_list[0] == "bash" and "bluetoothctl devices" in local_list[2]

    remote_list = remote_list_command("user@host")
    assert remote_list[0] == "ssh" and "user@host" in remote_list

    local_pair = local_pair_mac_command("AA:BB:CC:DD:EE:FF")
    assert local_pair[0] == "bash"
    assert "AA:BB:CC:DD:EE:FF" in local_pair[2]

    remote_pair = remote_pair_mac_command("user@host", "AA:BB:CC:DD:EE:FF")
    assert remote_pair[0] == "ssh" and "user@host" in remote_pair
    assert any("AA:BB:CC:DD:EE:FF" in part for part in remote_pair)
