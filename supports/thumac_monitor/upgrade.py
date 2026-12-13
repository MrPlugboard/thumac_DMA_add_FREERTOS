"""Command-line helpers for the workbench's upgrade pages."""
import base64
import os
import re
import shutil
import subprocess
import tempfile
import time
from pathlib import Path


def find_jlink():
    executable = shutil.which("JLink.exe")
    if executable:
        return executable
    for env in ("ProgramW6432", "ProgramFiles", "ProgramFiles(x86)"):
        if env in os.environ:
            candidates = list((Path(os.environ[env]) / "SEGGER").glob("JLink*/JLink.exe"))
            if candidates:
                return str(max(candidates, key=lambda path: path.stat().st_mtime))
    return ""


def program_hex(executable, image, serial_number="", report=None):
    temp_root = Path(tempfile.gettempdir()).resolve()
    stage = Path(tempfile.mkdtemp(prefix="thumac-flash-", dir=temp_root))
    cleanup_note = ""
    try:
        verified, log = _program_hex(stage, executable, image, serial_number, report)
    finally:
        # Python 3.8 TemporaryDirectory can recurse indefinitely on a Windows sharing violation.
        try:
            if stage.resolve().parent == temp_root:
                shutil.rmtree(stage)
        except OSError:
            cleanup_note = f"\n临时目录仍被占用，已保留：{stage}"
    return verified, log + cleanup_note


def _program_hex(stage, executable, image, serial_number, report):
    def update(status, chunk=""):
        if report:
            report(status, chunk)

    executable = str(executable)
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    base = [executable, "-NoGui", "1", "-ExitOnError", "1"]
    update("正在检查 USB J-Link…")
    (stage / "probes.jlink").write_text("ShowEmuList USB\nexit\n", encoding="ascii")
    try:
        probes = subprocess.run(base + ["-CommandFile", "probes.jlink"], cwd=stage,
                                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, errors="replace", timeout=10, creationflags=flags)
    except subprocess.TimeoutExpired:
        return False, "10 秒内未收到 J-Link USB 枚举结果。"
    serials = re.findall(r"(?im)^J-Link\[\d+\]:.*?Serial number:\s*(\d+)", probes.stdout)
    if probes.returncode or not serials:
        return False, probes.stdout + "\nUSB 枚举未找到可用的 J-Link，烧录未启动。"
    if serial_number and serial_number not in serials:
        return False, probes.stdout + f"\n找不到指定的 J-Link 序列号 {serial_number}，烧录未启动。"
    if not serial_number and len(serials) != 1:
        return False, probes.stdout + "\n检测到多个 J-Link，请填写目标序列号，烧录未启动。"
    selected = serial_number or serials[0]
    update(f"已识别 J-Link {selected}，正在连接 SWD…", probes.stdout)
    shutil.copyfile(image, stage / "firmware.hex")
    (stage / "flash.jlink").write_text("loadfile firmware.hex\nr\ng\nexit\n", encoding="ascii")
    command = base + ["-USB", selected, "-Device", "nRF52840_xxAA", "-If", "SWD", "-Speed", "4000",
                      "-AutoConnect", "1", "-CommandFile", "flash.jlink"]
    path = stage / "commander.log"
    log = ""
    timed_out = False
    with path.open("wb") as output, path.open("r", errors="replace") as reader:
        with subprocess.Popen(command, cwd=stage, stdin=subprocess.DEVNULL, stdout=output,
                              stderr=subprocess.STDOUT, creationflags=flags) as process:
            started = time.monotonic()
            while process.poll() is None:
                elapsed = int(time.monotonic() - started)
                chunk = reader.read()
                log += chunk
                if elapsed >= 180:
                    timed_out = True
                    process.kill()
                    process.wait()
                    break
                phase = "正在烧录和校验" if "Downloading file" in log else "正在连接 SWD"
                update(f"{phase} · {elapsed} 秒", chunk)
                try:
                    process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    pass
            log += reader.read()
            returncode = process.returncode
    download = re.search(r"Downloading file[^\n]*\n(.*?)(?=^J-Link>|\Z)",
                         log, re.IGNORECASE | re.MULTILINE | re.DOTALL)
    verified = not timed_out and returncode == 0 and bool(
        download and re.search(r"(?m)^\s*O\.K\.\s*$", download[1]))
    if timed_out:
        log += "\nJ-Link 运行超过 180 秒，流程已结束，写入状态未确认。"
    return verified, probes.stdout + "\n" + log


BLE_CONNECTIONS = r"""
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
Add-Type -AssemblyName System.Runtime.WindowsRuntime
$ble = [Windows.Devices.Bluetooth.BluetoothLEDevice, Windows.Devices.Bluetooth, ContentType=WindowsRuntime]
$null = [Windows.Devices.Bluetooth.BluetoothConnectionStatus, Windows.Devices.Bluetooth, ContentType=WindowsRuntime]
$info = [Windows.Devices.Enumeration.DeviceInformation, Windows.Devices.Enumeration, ContentType=WindowsRuntime]
$collection = [Windows.Devices.Enumeration.DeviceInformationCollection, Windows.Devices.Enumeration, ContentType=WindowsRuntime]
$selector = $ble::GetDeviceSelectorFromConnectionStatus([Windows.Devices.Bluetooth.BluetoothConnectionStatus]::Connected)
$operation = $info::FindAllAsync($selector)
$asTask = [System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object {
    $_.Name -eq 'AsTask' -and $_.IsGenericMethod -and $_.GetParameters().Count -eq 1
} | Select-Object -First 1
$task = $asTask.MakeGenericMethod($collection).Invoke($null, @($operation))
$devices = $task.GetAwaiter().GetResult()
foreach ($device in $devices) {
    if ($device.Name) { $device.Name } else { $device.Id }
}
"""


def connected_ble_devices():
    encoded = base64.b64encode(BLE_CONNECTIONS.encode("utf-16le")).decode("ascii")
    result = subprocess.run(["powershell.exe", "-NoProfile", "-NonInteractive", "-EncodedCommand", encoded],
                            capture_output=True, encoding="utf-8", errors="replace", timeout=15,
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if result.returncode:
        raise OSError(f"Windows BLE 查询退出码 {result.returncode}")
    return tuple(result.stdout.splitlines())
