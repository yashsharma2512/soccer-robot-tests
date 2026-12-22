"""Copy the main robot configuration into each standalone Arduino test."""
from pathlib import Path
from shutil import copyfile

root = Path(__file__).resolve().parent
for name in ("MotorTest", "APDSTest", "MPUHeadingTest", "IRRingTest"):
    copyfile(root / "GenericAPDSSoccer" / "RobotConfig.h", root / name / "RobotConfig.h")
    print(f"Updated {name}/RobotConfig.h")
