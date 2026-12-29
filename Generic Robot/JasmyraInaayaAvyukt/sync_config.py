"""Copy JasmyraInaayaAvyukt settings into the separate hardware test sketches."""
from pathlib import Path
from shutil import copyfile

root = Path(__file__).resolve().parent
for name in ("MotorTest", "APDSTest", "MPUHeadingTest", "IRRingTest"):
    copyfile(root / "RobotConfig.h", root / "hardware test" / name / "RobotConfig.h")
    print(f"Updated {name}/RobotConfig.h")
