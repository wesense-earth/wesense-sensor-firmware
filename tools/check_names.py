# Fails the build when a firmware symbol has the same name as a hardware register block.
# The chip's linker script only PROVIDEs those names, so ours would silently replace the
# hardware: a variable called PMU on the ESP32-C6 took every power setting and broke sleep.
import glob
import re
import subprocess

Import("env")  # noqa: F821 (PlatformIO)


def check(source, target, env):
    chip = env.BoardConfig().get("build.mcu")
    libs = env.PioPlatform().get_package_dir("framework-arduinoespressif32-libs")
    scripts = glob.glob(f"{libs}/{chip}/ld/{chip}.peripherals.ld")
    if not scripts:
        raise SystemExit(f"check_names: no {chip}.peripherals.ld under {libs}")
    with open(scripts[0]) as f:
        hardware = set(re.findall(r"PROVIDE\s*\(\s*(\w+)\s*=", f.read()))
    nm = env.subst("$CC").replace("-gcc", "-nm")
    symbols = subprocess.run([nm, str(target[0])], env=env["ENV"], capture_output=True, text=True, check=True).stdout
    # still hardware when absolute ("A"); any other type means something of ours took the name
    taken = sorted(p[2] for p in (line.split() for line in symbols.splitlines())
                   if len(p) == 3 and p[2] in hardware and p[1] != "A")
    if taken:
        print(f"check_names: rename {', '.join(taken)}: it replaces the {chip}'s hardware of that name")
        env.Exit(1)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.elf", env.VerboseAction(check, "Checking hardware names"))
