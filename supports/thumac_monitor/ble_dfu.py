"""Nordic nRF5 SDK Secure DFU over the computer's BLE adapter."""
import asyncio
import json
import struct
from binascii import crc32
from zipfile import BadZipFile, ZipFile


SERVICE = "0000fe59-0000-1000-8000-00805f9b34fb"
CONTROL = "8ec90001-f315-4f60-9fb8-838830daea50"
PACKET = "8ec90002-f315-4f60-9fb8-838830daea50"
CREATE, SET_PRN, CHECKSUM, EXECUTE, SELECT = 1, 2, 3, 4, 6
COMMAND_OBJECT, DATA_OBJECT = 1, 2
RESULTS = {2: "指令不受支持", 3: "参数无效", 4: "对象内存不足", 5: "对象校验失败",
           7: "对象类型不受支持", 8: "设备当前状态不允许此操作", 10: "设备操作失败"}
EXTENDED_RESULTS = {4: "初始化对象无效", 5: "固件版本过低", 6: "硬件版本不匹配",
                    7: "SoftDevice 不匹配", 8: "缺少签名", 9: "不支持的哈希类型",
                    10: "无法计算固件哈希", 11: "不支持的签名类型",
                    12: "固件哈希校验失败", 13: "空间不足"}


class DfuError(ValueError):
    pass


def read_application_zip(path):
    try:
        with ZipFile(path) as package:
            def read_member(name, limit):
                if not isinstance(name, str) or not 0 < package.getinfo(name).file_size <= limit:
                    raise DfuError("升级包文件为空或大小超出 nRF52840 应用范围。")
                return package.read(name)

            manifest = json.loads(read_member("manifest.json", 64 * 1024))["manifest"]
            if not isinstance(manifest, dict) or set(manifest) != {"application"}:
                raise DfuError("请选择只包含 application 的 Nordic DFU ZIP。")
            entry = manifest["application"]
            init_packet = read_member(entry["dat_file"], 4096)
            firmware = read_member(entry["bin_file"], 1024 * 1024)
    except (BadZipFile, KeyError, TypeError, RuntimeError, UnicodeError, json.JSONDecodeError) as exc:
        raise DfuError("无法读取 Nordic DFU ZIP，请检查 manifest.json 和对应的 .dat/.bin 文件。") from exc
    return init_packet, firmware


def run_ble(action):
    try:
        from bleak.exc import BleakError
    except ImportError as exc:
        raise DfuError("请在工作台使用的 Python 环境安装 Bleak：python -m pip install bleak==0.22.3") from exc
    try:
        return asyncio.run(action())
    except asyncio.TimeoutError as exc:
        raise DfuError("BLE 操作超时，请检查设备是否仍在 DFU 模式。") from exc
    except BleakError as exc:
        raise DfuError(str(exc)) from exc


def scan_dfu_devices():
    async def scan():
        from bleak import BleakScanner

        found = await BleakScanner.discover(timeout=5, return_adv=True)
        devices = []
        for device, advertisement in found.values():
            name = advertisement.local_name or device.name or ""
            if SERVICE in advertisement.service_uuids or name.casefold() == "dfutarg":
                devices.append((name or "Nordic DFU", device.address, device))
        return sorted(devices, key=lambda item: (item[0].casefold(), item[1]))

    return run_ble(scan)


class SecureDfu:
    def __init__(self, client, control, packet):
        self.client, self.control, self.packet = client, control, packet
        self.responses = asyncio.Queue()

    async def request(self, opcode, payload=b"", size=0):
        name = {CREATE: "创建对象", SET_PRN: "设置通知", CHECKSUM: "读取 CRC",
                EXECUTE: "执行对象", SELECT: "读取对象"}[opcode]
        try:
            await asyncio.wait_for(self.client.write_gatt_char(
                self.control, bytes([opcode]) + payload, response=True), 15)
            reply = await asyncio.wait_for(self.responses.get(), 20)
        except asyncio.TimeoutError as exc:
            raise DfuError(f"{name}超时，未收到设备确认。") from exc
        if len(reply) < 3 or reply[:2] != bytes([0x60, opcode]):
            raise DfuError(f"{name}收到无效响应（{reply.hex(' ')}）。")
        if reply[2] != 1:
            if reply[2] == 0x0B and len(reply) >= 4:
                reason = EXTENDED_RESULTS.get(reply[3], f"扩展错误 0x{reply[3]:02X}")
            else:
                reason = RESULTS.get(reply[2], f"错误码 0x{reply[2]:02X}")
            raise DfuError(f"{name}被 DFU bootloader 拒绝：{reason}。")
        if len(reply) != size + 3:
            raise DfuError(f"{name}响应长度不符。")
        return reply[3:]

    async def select(self, kind):
        reply = await self.request(SELECT, bytes([kind]), size=12)
        return struct.unpack("<III", reply)

    async def create(self, kind, size):
        await self.request(CREATE, struct.pack("<BI", kind, size))

    async def write(self, data, start, end, checksum):
        packet_size = max(1, self.packet.max_write_without_response_size)
        # Bound the number of writes queued before the peripheral acknowledges the data.
        for window in range(start, end, 8 * packet_size):
            stop = min(window + 8 * packet_size, end)
            for offset in range(window, stop, packet_size):
                await asyncio.wait_for(self.client.write_gatt_char(
                    self.packet, data[offset:min(offset + packet_size, stop)], response=False), 15)
            checksum = crc32(data[window:stop], checksum)
            reply = await self.request(CHECKSUM, size=8)
            if struct.unpack("<II", reply) != (stop, checksum):
                raise DfuError(f"在 {stop:,} 字节处校验失败，请重新扫描同一设备并用同一个包重试。")
        return checksum

    async def upload(self, init_packet, firmware, progress):
        await self.client.start_notify(self.control, lambda _, data: self.responses.put_nowait(bytes(data)))
        await self.request(SET_PRN, b"\0\0")
        progress("正在发送并验证签名初始化对象…", 0)
        limit, offset, checksum = await self.select(COMMAND_OBJECT)
        if len(init_packet) > limit:
            raise DfuError("签名初始化对象超过设备允许的大小。")
        if not 0 < offset <= len(init_packet) or crc32(init_packet[:offset]) != checksum:
            await self.create(COMMAND_OBJECT, len(init_packet))
            offset, checksum = 0, 0
        await self.write(init_packet, offset, len(init_packet), checksum)
        await self.request(EXECUTE)

        limit, offset, checksum = await self.select(DATA_OBJECT)
        total = len(firmware)
        if not limit or offset > total:
            raise DfuError("设备返回的对象大小或续传位置无效。")
        if crc32(firmware[:offset]) != checksum:
            boundary = offset - (offset % limit or limit)
            if boundary < 0:
                raise DfuError("设备的续传状态与所选固件不符。")
            offset, checksum = boundary, crc32(firmware[:boundary])
        elif offset:
            if offset % limit and offset < total:
                end = min(offset - offset % limit + limit, total)
                checksum = await self.write(firmware, offset, end, checksum)
                offset = end
            await self.request(EXECUTE)

        while offset < total:
            progress(f"正在发送应用固件 · {offset:,} / {total:,} 字节", 100 * offset / total)
            end = min(offset + limit, total)
            await self.create(DATA_OBJECT, end - offset)
            checksum = await self.write(firmware, offset, end, checksum)
            await self.request(EXECUTE)
            offset = end
        progress("Bootloader 已确认完整镜像，设备将重启。", 100)


def upload_dfu(device, init_packet, firmware, progress):
    async def upload():
        from bleak import BleakClient

        progress("正在连接目标 DFU 设备…", 0)
        async with BleakClient(device, timeout=15, winrt={"use_cached_services": False}) as client:
            service = client.services.get_service(SERVICE)
            control = service.get_characteristic(CONTROL) if service else None
            packet = service.get_characteristic(PACKET) if service else None
            if not control or not packet:
                raise DfuError("目标没有 Nordic Secure DFU 特征，请确认设备已进入 DFU 模式。")
            await SecureDfu(client, control, packet).upload(init_packet, firmware, progress)

    run_ble(upload)
