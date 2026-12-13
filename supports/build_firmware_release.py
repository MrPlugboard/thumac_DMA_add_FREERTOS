"""Package prebuilt Keil images into versioned firmware release assets."""

import argparse
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
APPLICATION = ROOT / ("examples/ble_peripheral/ble_app_buttonless_dfu/pca10056/"
                      "s140/arm5_no_packs/_build/nrf52840_xxaa.hex")
BOOTLOADER = ROOT / ("examples/dfu/secure_bootloader/pca10056_s140_ble/arm5_no_packs/"
                     "_build/nrf52840_xxaa_s140.hex")
SOFTDEVICE = ROOT / "components/softdevice/s140/hex/s140_nrf52_7.2.0_softdevice.hex"


def package(args):
    if not re.fullmatch(r"v\d+\.\d+\.\d+(?:-[A-Za-z0-9]+(?:[.-][A-Za-z0-9]+)*)?", args.tag):
        raise ValueError("Use a release tag such as v1.2.0 or v1.2.0-rc.1.")
    if not (0 <= args.application_version <= 0xFFFFFFFF and 0 <= args.bootloader_version <= 0xFFFFFFFF):
        raise ValueError("Nordic firmware versions must be unsigned 32-bit integers.")
    key_text = os.environ.get("THUMAC_DFU_KEY")
    if not key_text:
        raise ValueError("Set THUMAC_DFU_KEY to the path of the DFU signing private key.")
    key = Path(key_text).resolve()
    inputs = (args.application, key) if args.ota_only else (args.application, args.bootloader, SOFTDEVICE, key)
    for path in inputs:
        if not path.is_file():
            raise FileNotFoundError(path)
    commands = ("nrfutil",) if args.ota_only else ("nrfutil", "mergehex")
    executables = {name: shutil.which(name) for name in commands}
    for name, executable in executables.items():
        if not executable:
            raise ValueError(f"{name} is required on PATH.")

    output = ROOT / "output/firmware"
    output.mkdir(parents=True, exist_ok=True)
    destination = output / (f"{args.tag}-ota" if args.ota_only else args.tag)
    if destination.exists():
        raise FileExistsError(f"Release assets already exist: {destination}")
    stage = Path(tempfile.mkdtemp(prefix=".thumac-release-", dir=output))
    prefix = f"thumac-{args.tag}"
    version = str(args.application_version)

    def run(tool, *options):
        subprocess.run([executables[tool], *map(str, options)], check=True)

    try:
        application = stage / f"{prefix}-app.hex"
        shutil.copyfile(args.application, application)
        ota = stage / f"{prefix}-ota.zip"
        run("nrfutil", "pkg", "generate", "--hw-version", 52, "--application-version", version,
            "--application", application, "--sd-req", "0x0100", "--key-file", key, ota)
        assets = [ota]
        if args.ota_only:
            application.unlink()
        else:
            settings = stage / "settings.hex"
            combined = stage / "combined.hex"
            factory = stage / f"{prefix}-factory.hex"
            run("nrfutil", "settings", "generate", "--family", "NRF52840", "--application", application,
                "--application-version", version, "--bootloader-version", args.bootloader_version,
                "--bl-settings-version", 2, settings)
            run("mergehex", "-m", SOFTDEVICE, args.bootloader, application, "-o", combined)
            run("mergehex", "-m", combined, settings, "-o", factory)
            settings.unlink()
            combined.unlink()
            assets.extend((application, factory))
        sums = "".join(f"{hashlib.sha256(file.read_bytes()).hexdigest()}  {file.name}\n"
                       for file in sorted(assets))
        (stage / "SHA256SUMS.txt").write_bytes(sums.encode("ascii"))
        stage.rename(destination)
    finally:
        if stage.is_dir() and stage.resolve().parent == output.resolve():
            shutil.rmtree(stage, ignore_errors=True)
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tag", help="Release tag, for example v1.2.0")
    parser.add_argument("application_version", type=int, help="Numeric Nordic DFU application version")
    parser.add_argument("--bootloader-version", type=int, default=1)
    parser.add_argument("--application", type=Path, default=APPLICATION)
    parser.add_argument("--bootloader", type=Path, default=BOOTLOADER)
    parser.add_argument("--ota-only", action="store_true")
    try:
        print(f"Firmware assets: {package(parser.parse_args())}")
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Firmware packaging failed: {exc}\n")


if __name__ == "__main__":
    main()
